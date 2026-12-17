"""Bounded RGB-D-only IPC for the existing real CPU ORB-SLAM3 backend."""
import json
import os
from pathlib import Path
import selectors
import struct
import subprocess
import sys
import time
import numpy as np
if __package__:
    from .project_paths import slam_root
else:
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
    from visual_runtime.project_paths import slam_root

MAGIC=0x56534C31
HEADER=struct.Struct("<IIIIQd")
ROOT=Path(__file__).resolve().parents[2]
VOCAB=slam_root()/"data/processed/ORBvoc.txt"


def settings_file(path, intrinsic, width, height, fps=15.):
    k=np.asarray(intrinsic)
    values={"Camera.type":'"PinHole"',"Camera.fx":float(k[0,0]),"Camera.fy":float(k[1,1]),
            "Camera.cx":float(k[0,2]),"Camera.cy":float(k[1,2]),"Camera.k1":0.,"Camera.k2":0.,
            "Camera.p1":0.,"Camera.p2":0.,"Camera.k3":0.,"Camera.width":width,"Camera.height":height,
            "Camera.fps":fps,"Camera.bf":40.,"Camera.RGB":1,"ThDepth":40.,"DepthMapFactor":1.,
            "ORBextractor.nFeatures":1800,"ORBextractor.scaleFactor":1.2,"ORBextractor.nLevels":8,
            "ORBextractor.iniThFAST":12,"ORBextractor.minThFAST":5,
            "Viewer.KeyFrameSize":.05,"Viewer.KeyFrameLineWidth":1.,"Viewer.GraphLineWidth":.9,
            "Viewer.PointSize":2.,"Viewer.CameraSize":.08,"Viewer.CameraLineWidth":3.,
            "Viewer.ViewpointX":0.,"Viewer.ViewpointY":-.7,"Viewer.ViewpointZ":-1.8,"Viewer.ViewpointF":500.,
            "System.SaveAtlasToFile":'"atlas"'}
    path.write_text("%YAML:1.0\n\n"+"\n".join(f"{key}: {value}" for key,value in values.items())+"\n")
    return path


class OrbProcess:
    def __init__(self, settings, output, timeout=45.):
        self.timeout=timeout;self.sequence=0;self.closed=False
        self.output=Path(output).resolve();self.output.mkdir(parents=True,exist_ok=True)
        env=os.environ.copy()
        # Same SONAME16, system build includes the legacy symbols required by
        # system GDAL/spatialite. Scope this loader fix to the SLAM worker.
        env["LD_PRELOAD"]="/usr/lib/x86_64-linux-gnu/libxml2.so.16"
        self.log=(self.output/"worker.log").open("wb")
        self.process=subprocess.Popen([sys.executable,str(Path(__file__).resolve()),"--worker",
            str(VOCAB),str(Path(settings).resolve()),str(self.output)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,
            stderr=self.log,bufsize=0,env=env,cwd=self.output)
        os.set_blocking(self.process.stdin.fileno(),False)
        try:
            ready=self.receive()
            if not ready.get("ready"):raise RuntimeError(f"ORB worker failed: {ready}")
        except BaseException:
            self.process.terminate();self.process.wait(timeout=10);self.log.close()
            raise

    def write(self,data):
        view=memoryview(data);sent=0;deadline=time.monotonic()+self.timeout
        with selectors.DefaultSelector() as selector:
            selector.register(self.process.stdin,selectors.EVENT_WRITE)
            while sent<len(view):
                remaining=deadline-time.monotonic()
                if remaining<=0 or not selector.select(max(0.,remaining)):
                    raise TimeoutError("ORB worker input deadline")
                try:count=os.write(self.process.stdin.fileno(),view[sent:sent+65536])
                except BlockingIOError:continue
                if count<=0:raise BrokenPipeError("ORB worker closed input")
                sent+=count

    def read(self, n):
        result=bytearray();deadline=time.monotonic()+self.timeout
        with selectors.DefaultSelector() as selector:
            selector.register(self.process.stdout,selectors.EVENT_READ)
            while len(result)<n:
                remaining=deadline-time.monotonic()
                if remaining<=0 or not selector.select(max(0.,remaining)):
                    raise TimeoutError("ORB worker response deadline")
                chunk=os.read(self.process.stdout.fileno(),n-len(result))
                if not chunk:
                    try:code=self.process.wait(timeout=1.)
                    except subprocess.TimeoutExpired:code="stdout closed while worker remains alive"
                    raise RuntimeError(f"ORB worker exited {code}; see {self.output/'worker.log'}")
                result.extend(chunk)
        return bytes(result)

    def receive(self):
        n=struct.unpack("<I",self.read(4))[0]
        if n>4*1024*1024:raise RuntimeError("ORB response exceeds bounded message capacity")
        return json.loads(self.read(n))

    def track(self,rgb,depth,timestamp):
        if self.closed:raise RuntimeError("ORB worker closed")
        if rgb.dtype!=np.uint8 or depth.dtype!=np.float32 or rgb.shape!=(*depth.shape,3):
            raise ValueError("ORB IPC requires explicit RGB uint8 and optical depth float32")
        h,w=depth.shape
        if not 0<w<=1280 or not 0<h<=720:raise ValueError("RGB-D message shape")
        self.sequence+=1
        self.write(HEADER.pack(MAGIC,1,w,h,self.sequence,float(timestamp)))
        self.write(np.ascontiguousarray(rgb).tobytes())
        self.write(np.ascontiguousarray(depth).tobytes())
        return self.receive()

    def close(self):
        if self.closed:return
        self.closed=True
        try:
            self.write(HEADER.pack(MAGIC,1,0,0,self.sequence+1,0.))
            self.process.stdin.close()
            self.receive()
            code=self.process.wait(timeout=45)
            if code:raise RuntimeError(f"ORB worker exit {code}")
        finally:
            if self.process.poll() is None:
                self.process.terminate()
                self.process.wait(timeout=10)
            self.log.close()


def worker(vocabulary, settings, output):
    response=os.fdopen(os.dup(1),"wb",buffering=0)
    os.dup2(2,1) # ORB's C++ logging is stderr; preserved descriptor carries protocol only.
    import visual_slam
    def send(data):
        raw=json.dumps(data,allow_nan=False).encode()
        for packet in (struct.pack("<I",len(raw)),raw):
            view=memoryview(packet);sent=0
            while sent<len(view):
                count=response.write(view[sent:])
                if not count:raise BrokenPipeError("ORB result channel closed")
                sent+=count
    def read(n):
        result=bytearray()
        while len(result)<n:
            part=sys.stdin.buffer.read(n-len(result))
            if not part:raise EOFError("RGB-D input closed")
            result.extend(part)
        return result
    from scipy.spatial.transform import Rotation
    directory=Path(output)
    online=(directory/"OnlineCameraTrajectory.txt").open("w")
    online_index=(directory/"online_pose_index.jsonl").open("w")
    slam=visual_slam.OrbSlam(vocabulary,settings);send({"ready":True})
    try:
        while True:
            magic,version,w,h,seq,ts=HEADER.unpack(read(HEADER.size))
            if magic!=MAGIC or version!=1:raise ValueError("Invalid IPC ABI")
            if w==h==0:break
            if not 0<w<=1280 or not 0<h<=720:raise ValueError("Invalid IPC shape")
            rgb=np.frombuffer(read(w*h*3),np.uint8).reshape(h,w,3)
            depth=np.frombuffer(read(w*h*4),np.float32).reshape(h,w)
            result=slam.track(rgb,depth,ts)
            online_index.write(json.dumps({"timestamp":ts,"sequence":seq,"valid":result["valid"],
                "tracking_state":result["tracking_state"],"map_id":result["map_id"],"big_change_index":result["big_change_index"]})+"\n")
            if result["valid"]:
                pose=result["T_map_camera"];values=[ts,*pose[:3,3],*Rotation.from_matrix(pose[:3,:3]).as_quat()]
                online.write(" ".join(f"{float(v):.9f}" for v in values)+"\n")
            if seq%15==0:online.flush();online_index.flush()
            for key in ["T_map_camera","map_points"]:result[key]=result[key].tolist()
            result["sequence"]=seq;send(result)
    finally:
        online.close();online_index.close()
        status=slam.save(str(directory/"CameraTrajectory.txt"),str(directory/"KeyFrameTrajectory.txt"))
        (directory/"trajectory_export.json").write_text(json.dumps(status,indent=2))
    send({"closed":True})


if __name__=="__main__" and sys.argv[1]=="--worker":worker(*sys.argv[2:5])
