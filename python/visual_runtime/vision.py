"""Bounded asynchronous real RGB-D SLAM/geometry/semantic work; no simulator access."""
import json
from pathlib import Path
import queue
import threading
import time
import numpy as np
from dataclasses import asdict
from .cup import cup_from_depth
import visual_native as geometry
import visual_navigation as navigation
from .slam_process import OrbProcess,settings_file
from .terrain_geometry import extract_depth_edges,correct_stair_camera
from .lateral_terrain import extract_lateral_edges


class VisionWorker:
    def __init__(self,intrinsic,output,width=320,height=240,depth_contract="generic_planar_v1",navigation_grid=None,terrain_shape=None,snapshot_geometry=False,stair_pitch_correction=False,lateral_terrain_alignment=False,memory_seconds=0.):
        self.output=Path(output);self.output.mkdir(parents=True,exist_ok=True)
        self.memories=[]
        if memory_seconds:
            from .keyframe_memory import TerrainMemory
            self.memories=[TerrainMemory(memory_seconds,stride=5) for _ in range(2)]
        self.intrinsic=np.array(intrinsic,dtype=float,copy=True)
        self.map=navigation.NavigationMap(*(navigation_grid or (-6.,-6.,.04,650,450)))
        if depth_contract not in ("generic_planar_v1","newton_planar_zero_miss_v1"):raise ValueError("Unknown depth contract")
        self.depth_contract=depth_contract
        self.snapshot_geometry=bool(snapshot_geometry)
        self.stair_pitch_correction=bool(stair_pitch_correction)
        self.lateral_terrain_alignment=bool(lateral_terrain_alignment)
        self.zero_miss=depth_contract=="newton_planar_zero_miss_v1"
        self.free_space=navigation.DepthFreeSpace()
        self.jobs=queue.Queue(maxsize=1);self.results=queue.Queue(maxsize=1)
        self.stop_event=threading.Event();self.dropped=0;self.failure=None
        self.camera=geometry.Camera(float(intrinsic[0,0]),float(intrinsic[1,1]),float(intrinsic[0,2]),float(intrinsic[1,2]),.08,15.,False)
        self.gpu=geometry.GpuPipeline(width,height,geometry.Grid(-1000,-1000,1,1,1))
        terrain_h,terrain_w=terrain_shape if terrain_shape is not None else (height,width)
        self.terrain_gpu=geometry.GpuPipeline(terrain_w,terrain_h,geometry.Grid(-1000,-1000,1,1,1))
        self.slam=OrbProcess(settings_file(self.output/"camera.yaml",intrinsic,width,height).resolve(),self.output/"slam")
        self.alignment=None;self.map_id=None;self.big_change=None
        self.trace=[];self.thread=threading.Thread(target=self.run,name="rgbd_slam_mapper",daemon=True);self.thread.start()

    def submit(self,packet):
        if self.failure:raise RuntimeError(self.failure)
        packet["wall_submitted_ns"]=time.perf_counter_ns()
        if self.jobs.full():
            try:self.jobs.get_nowait();self.dropped+=1
            except queue.Empty:pass
        self.jobs.put_nowait(packet)

    def latest(self):
        try:return self.results.get_nowait()
        except queue.Empty:return None

    def run(self):
        try:
            while not self.stop_event.is_set() or not self.jobs.empty():
                try:packet=self.jobs.get(timeout=.1)
                except queue.Empty:continue
                start=time.perf_counter();start_ns=time.perf_counter_ns();ts=packet["timestamp"]
                result=self.slam.track(packet["rgb"],packet["depth"],ts)
                predicted=packet["T_odom_camera"]
                valid=bool(result["valid"]);changed=False
                if valid:
                    camera=np.asarray(result["T_map_camera"],dtype=float)
                    if self.alignment is None or result["map_id"]!=self.map_id:
                        self.alignment=predicted@np.linalg.inv(camera)
                        changed=self.map_id is not None
                    elif self.big_change is not None and result["big_change_index"]!=self.big_change:
                        # Keep local odom continuous when the global map changes.
                        self.alignment=predicted@np.linalg.inv(camera);changed=True
                    self.map_id=result["map_id"];self.big_change=result["big_change_index"]
                    corrected=self.alignment@camera
                    if np.linalg.norm(corrected[:3,3]-predicted[:3,3])>.4:
                        valid=False;corrected=predicted
                else:corrected=predicted
                # Dense local geometry and planner queries share the fused odom
                # snapshot. The independent SLAM pose is a filter measurement,
                # not a second, slightly different coordinate frame for points.
                boxes=packet["self_geometry_boxes"]
                cloud=self.gpu.run(packet["depth"],self.camera,predicted.astype(np.float32).reshape(-1).tolist(),True)["points"]
                cloud=navigation.filter_self(cloud,boxes)
                edges=[];lateral_edges=[];pitch_corrections=[];geometry_camera=predicted
                if self.snapshot_geometry:
                    h,w=packet['depth'].shape
                    if self.stair_pitch_correction:
                        cloud,geometry_camera,pitch=correct_stair_camera(cloud,w,h,predicted,ts,0)
                        pitch_corrections.append(pitch)
                    edges.extend(extract_depth_edges(cloud,w,h,geometry_camera,ts,0))
                    if self.lateral_terrain_alignment:lateral_edges.extend(extract_lateral_edges(cloud,w,h,geometry_camera,ts,0))
                self.map.update(np.ascontiguousarray(cloud,dtype=np.float32),ts)
                self.free_space.observe(0,packet['depth'],self.intrinsic,geometry_camera,ts,packet['sequence'],15.,15. if self.zero_miss else 0.)
                free_views=[{'camera_id':0,'timestamp':ts,'sequence':packet['sequence'],
                    'intrinsics':self.intrinsic.tolist(),'T_odom_optical':geometry_camera.tolist()}]
                if "terrain_depth" in packet:
                    k=packet["terrain_intrinsic"]
                    calibration=geometry.Camera(float(k[0,0]),float(k[1,1]),float(k[0,2]),float(k[1,2]),.08,6.,False)
                    terrain=self.terrain_gpu.run(packet["terrain_depth"],calibration,
                        packet["T_odom_terrain"].astype(np.float32).reshape(-1).tolist(),True)["points"]
                    terrain=navigation.filter_self(terrain,boxes)
                    terrain_camera=packet['T_odom_terrain']
                    if self.snapshot_geometry:
                        h,w=packet['terrain_depth'].shape
                        if self.stair_pitch_correction:
                            terrain,terrain_camera,pitch=correct_stair_camera(terrain,w,h,terrain_camera,packet['terrain_timestamp'],1)
                            pitch_corrections.append(pitch)
                        edges.extend(extract_depth_edges(terrain,w,h,terrain_camera,packet['terrain_timestamp'],1))
                        if self.lateral_terrain_alignment:lateral_edges.extend(extract_lateral_edges(terrain,w,h,terrain_camera,packet['terrain_timestamp'],1))
                    self.map.update(np.ascontiguousarray(terrain,dtype=np.float32),packet["terrain_timestamp"])
                    self.free_space.observe(1,packet['terrain_depth'],k,terrain_camera,packet['terrain_timestamp'],packet['sequence'],6.,6. if self.zero_miss else 0.)
                    free_views.append({'camera_id':1,'timestamp':packet['terrain_timestamp'],'sequence':packet['sequence'],
                        'intrinsics':k.tolist(),'T_odom_optical':terrain_camera.tolist()})
                detected=navigation.detect_red_object(packet["rgb"],packet["depth"],self.intrinsic,predicted)
                cup=cup_from_depth(packet["rgb"],packet["depth"],self.intrinsic,predicted,detected.position) if detected.valid else None
                rim=cup_from_depth(packet["rgb"],packet["depth"],self.intrinsic,predicted,
                                   detected.position,with_diameter=True) if detected.valid and packet.get("ftp") else None
                head_cloud=cloud
                if "policy_depth" in packet:
                    if not hasattr(self,"policy_gpu"):self.policy_gpu=geometry.GpuPipeline(64,36,geometry.Grid(-1000,-1000,1,1,1))
                    k=packet["policy_intrinsic"];calibration=geometry.Camera(float(k[0,0]),float(k[1,1]),float(k[0,2]),float(k[1,2]),.08,6.,False)
                    cloud=self.policy_gpu.run(packet["policy_depth"],calibration,packet["T_odom_policy"].astype(np.float32).reshape(-1).tolist(),True)["points"]
                    self.map.update(np.ascontiguousarray(navigation.filter_self(cloud,boxes),np.float32),ts)
                    self.free_space.observe(2,packet['policy_depth'],k,packet['T_odom_policy'],ts,packet['sequence'],6.,6. if self.zero_miss else 0.)
                    free_views.append({'camera_id':2,'timestamp':ts,'sequence':packet['sequence'],
                        'intrinsics':k.tolist(),'T_odom_optical':packet['T_odom_policy'].tolist()})
                for view in free_views:
                    view["depth_contract"]=self.depth_contract
                    view["zero_miss_ray_range_m"]=(15. if view["camera_id"]==0 else 6.) if self.zero_miss else 0.
                goal=navigation.detect_color_object(packet["rgb"],packet["depth"],self.intrinsic,predicted,1)
                guide=navigation.detect_color_object(packet["rgb"],packet["depth"],self.intrinsic,predicted,2)
                output={"timestamp":ts,"sequence":packet["sequence"],"valid":valid,
                    "tracking_state":result["tracking_state"],"features":result["features"],
                    "tracked_map_points":result["tracked_map_points"],"map_id":result["map_id"],
                    "map_changed":changed,"T_odom_base_vision":corrected@np.linalg.inv(packet["T_base_camera"]),
                    "depth_free_space_views":free_views,
                    "T_odom_base_predicted":packet["T_odom_base"],"T_odom_camera":predicted,"T_odom_camera_measurement":corrected,
                    "detected":bool(detected.valid),"target_position":detected.position.copy() if detected.valid else None,
                    "cup_center":cup if rim is None else rim[0],
                    "cup_diameter":None if rim is None else rim[1],
                    "target_extent":detected.extent.copy() if detected.valid else None,"target_confidence":detected.confidence,
                    "goal_visible":bool(goal.valid),"goal_position":goal.position.copy() if goal.valid else None,
                    "guide_visible":bool(guide.valid),"guide_position":guide.position.copy() if guide.valid else None,
                    "wall_ms":(time.perf_counter()-start)*1000,
                    "wall_queue_wait_ms":(start_ns-packet["wall_submitted_ns"])/1e6,
                    "wall_result_ready_ns":time.perf_counter_ns()}
                if self.snapshot_geometry:
                    output['terrain_map_snapshot']=self.map.snapshot()
                    output['terrain_snapshot_sequence']=packet['sequence']
                    output['terrain_depth_edges']=[asdict(edge) for edge in edges]
                    output['terrain_lateral_edges']=[asdict(edge) for edge in lateral_edges]
                    output['precise_terrain_edges']=True
                    output['terrain_camera_pitch']=pitch_corrections
                    output['T_odom_camera_geometry']=geometry_camera
                if getattr(self,'memories',None):
                    relative_ok=bool(result['valid'] and result['tracked_map_points']>=20)
                    M=np.eye(4) if relative_ok else None
                    output['memory_map_from_odom']=M.tolist() if relative_ok else None
                    output['memory_frame']='local_odom'
                    frames=[(ts,geometry_camera,self.intrinsic,packet['depth'],head_cloud)]
                    if 'terrain_depth' in packet:
                        frames.append((packet['terrain_timestamp'],terrain_camera,packet['terrain_intrinsic'],
                                       packet['terrain_depth'],terrain))
                    output['terrain_memory']=[]
                    output['memory_clouds']=[]
                    for camera_id,(stamp,transform,intrinsic,depth,points) in enumerate(frames):
                        fused,meta=self.memories[camera_id].update(
                            stamp,packet['sequence'],result['map_id'],relative_ok,changed,transform,intrinsic,
                            depth,points,result['tracked_map_points'],M,packet['rgb'] if camera_id==0 else None)
                        output['terrain_memory'].append(meta)
                        output['memory_clouds'].append(fused)
                    if packet['sequence']%12==1:
                        np.savez(self.output/f"terrain_memory_{packet['sequence']:06d}.npz",
                                 **{f"camera_{i}":v for i,v in enumerate(output['memory_clouds'])})
                    output['wall_ms']=(time.perf_counter()-start)*1000
                    output['wall_result_ready_ns']=time.perf_counter_ns()
                self.trace.append({key:(value.tolist() if isinstance(value,np.ndarray) else value)
                    for key,value in output.items() if key not in ('terrain_map_snapshot','memory_clouds')})
                if self.results.full():
                    try:self.results.get_nowait()
                    except queue.Empty:pass
                self.results.put_nowait(output)
        except Exception as error:
            import traceback
            self.failure=f"{type(error).__name__}: {error}\n{traceback.format_exc()}"
        finally:
            try:self.slam.close()
            except Exception as error:self.failure=self.failure or str(error)
            (self.output/"trace.json").write_text(json.dumps(self.trace,indent=2))
            if self.trace:np.save(self.output/"observed_map.npy",self.map.export_cells(self.trace[-1]["timestamp"]))
            (self.output/"summary.json").write_text(json.dumps({"frames":len(self.trace),
                "tracking":sum(r["valid"] for r in self.trace),"dropped_frames":self.dropped,"failure":self.failure},indent=2))

    def close(self):
        self.stop_event.set();self.thread.join(timeout=55)
        if self.thread.is_alive():raise TimeoutError("Vision worker did not stop within bounded deadline")
        if self.failure:raise RuntimeError(self.failure)
