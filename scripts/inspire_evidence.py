"""Verify and render the recorded contact bench, without changing the trajectory."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2
import mujoco as mj
import numpy as np
from simulation.inspire_hands import contact_scene


def audit(run, trace):
    m=contact_scene(float(trace['diameter']),float(trace['mu']),audit=True)
    d=mj.MjData(m)
    bore=m.geom('bore').id
    digits=[g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.startswith('right_')]
    minimum=.1
    worst_position=worst_speed=0.
    limited=np.flatnonzero(m.jnt_limited)
    ids=m.jnt_qposadr[limited]
    lo,hi=m.jnt_range[limited].T
    q=trace['qpos']
    for state in q:
        d.qpos[:]=state
        mj.mj_fwdPosition(m,d)
        for g in digits:
            minimum=min(minimum,mj.mj_geomDistance(m,d,g,bore,.1,None))
    worst_position=max(0.,np.max(lo-q[:,ids]),np.max(q[:,ids]-hi))
    worst_speed=np.max(abs(np.diff(q[:,ids],axis=0)))/float(trace['dt'])
    result=dict(frames=len(q),min_right_hand_bore_gap_m=minimum,
                max_finger_limit_excess_rad=worst_position,peak_finger_speed_rad_s=worst_speed)
    (run/'geometry.json').write_text(json.dumps(result,indent=2))
    print(run,result,flush=True)


def render(run, trace):
    m=contact_scene(float(trace['diameter']),float(trace['mu']))
    d=mj.MjData(m)
    q=trace['qpos']
    data=np.loadtxt(run/'loads.csv',delimiter=',',skiprows=1)
    stride=round(1/(25*float(trace['dt'])))
    out=run.parents[1]/'figures'/run.name
    out.mkdir(exist_ok=True,parents=True)
    cams=[]
    for az,el in [(90,-89.9),(156,-9)]:
        cam=mj.MjvCamera()
        mj.mjv_defaultCamera(cam)
        cam.azimuth=az
        cam.elevation=el
        cam.lookat[:]=[-.035,.015,.14]
        cam.distance=.55
        cams.append(cam)
    options=mj.MjvOption()
    options.sitegroup[:]=0
    command=['ffmpeg','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s','1280x544',
             '-r','25','-i','-','-c:v','libx264','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart',str(run/'contact_views.mp4')]
    with mj.Renderer(m,480,640) as renderer, subprocess.Popen(command,stdin=subprocess.PIPE) as video:
        for i in range(0,len(q),stride):
            d.qpos[:]=q[i]
            mj.mj_forward(m,d)
            frame=np.full((544,1280,3),[17,27,40],dtype=np.uint8)
            for j,cam in enumerate(cams):
                renderer.update_scene(d,camera=cam,scene_option=options)
                frame[32:512,j*640:(j+1)*640]=renderer.render()
            t=data[i,0]
            lines=[(16,23,'INSPIRE FTP    /    TOP VIEW'),(656,23,'SIDE VIEW    /    WRIST STAGE SIMULATION'),
                   (16,535,f'{t:.2f} s      Base gap  {1000*data[i,4]:.1f} mm      Tilt  {data[i,5]:.1f} deg'),
                   (656,535,f'Left palm  {data[i,12]:.2f} N      Loaded right digits  {sum(data[i,6:11]>.05)} / 5')]
            for x,y,label in lines:
                cv2.putText(frame,label,(x,y),cv2.FONT_HERSHEY_SIMPLEX,.58,(227,242,255),1,cv2.LINE_AA)
            video.stdin.write(frame.tobytes())
            if i in (800,2400,3680,4840,6800):
                cv2.imwrite(str(out/f'grip_{i}.png'),cv2.cvtColor(frame,cv2.COLOR_RGB2BGR))
        video.stdin.close()
        if video.wait():
            raise RuntimeError('Contact replay encoding failed')


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('runs',type=Path,nargs='+')
    parser.add_argument('--render',action='store_true')
    args=parser.parse_args()
    for run in args.runs:
        with np.load(run/'motion.npz') as trace:
            if args.render:
                render(run,trace)
            else:
                audit(run,trace)
