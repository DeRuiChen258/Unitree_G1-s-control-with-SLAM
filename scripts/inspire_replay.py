"""Full-body and torso-camera replay of integrated states."""
from pathlib import Path
import subprocess
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import cv2
import mujoco as mj
import numpy as np
from simulation.inspire_hands import articulated_g1


def replay(run):
    trace=np.load(run/'plant.npz')
    m=articulated_g1(table_xy=trace['xy'])
    d=mj.MjData(m)
    cam=mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    cam.lookat[:]=[.9,0,.56]
    cam.distance=1.9
    cam.elevation=-14
    cam.azimuth=113
    opt=mj.MjvOption()
    opt.sitegroup[:]=0
    loads=np.loadtxt(run/'plant.csv',delimiter=',',skiprows=1)
    cmd=['ffmpeg','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s','1280x528','-r','25','-i','-',
         '-c:v','libx264','-pix_fmt','yuv420p','-crf','17','-movflags','+faststart',str(run/'dual_view.mp4')]
    with mj.Renderer(m,480,640) as renderer,subprocess.Popen(cmd,stdin=subprocess.PIPE) as video:
        for i,q in enumerate(trace['qpos'][::4]):
            d.qpos[:]=q
            mj.mj_forward(m,d)
            frame=np.full((528,1280,3),22,np.uint8)
            for k,view in enumerate([cam,'ego']):
                renderer.update_scene(d,camera=view,scene_option=opt)
                frame[:480,k*640:(k+1)*640]=renderer.render()
            row=loads[i*40]
            label=f'G1   /   MuJoCo replay     {row[0]:.2f} s                   Torso camera      |      Palm {row[6]:.2f} N      |      Fingers {sum(row[9:]>.05)}/5'
            cv2.putText(frame,label,(18,510),cv2.FONT_HERSHEY_SIMPLEX,.7,(245,245,245),1,cv2.LINE_AA)
            video.stdin.write(frame.tobytes())
            if i in (0,60,95,125,175):
                cv2.imwrite(str(run/f'frame_{i}.jpg'),frame[:,:,::-1])
        video.stdin.close()
        if video.wait():
            raise RuntimeError('Video encoding failed')


if __name__=='__main__':
    replay(Path(sys.argv[1]))
