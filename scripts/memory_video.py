"""Composite original body video with last recorded down-camera memory snapshot."""
import json
from pathlib import Path
import subprocess
import sys
import cv2
import numpy as np


def panel(d,r):
    canvas=np.full((540,600,3),(32,24,17),np.uint8)
    def label(s,x,y,color=(235,238,241),scale=.62):
        cv2.putText(canvas,s,(x,y),0,scale,color,1,cv2.LINE_AA)
    if r is None:
        label('Waiting for visual memory',36,44)
        return canvas
    pts=np.load(d/'vision'/f"terrain_memory_{r['sequence']:06d}.npz")['camera_1']
    meta=r['terrain_memory'][1]
    T=np.asarray(r['T_odom_base_predicted'])
    rel=pts[:,:3]-T[:3,3]
    u=np.rint(218+rel[:,0]*285).astype(int)
    v=np.rint(286-rel[:,1]*285).astype(int)
    label('G1   /   Terrain memory',28,40,scale=.82)
    label(f"Snapshot  {r['timestamp']:.2f} s    |    Top view    +X >",28,75)
    for old,color in [(True,(67,174,255)),(False,(203,206,43))]:
        mask=((pts[:,3]<r['timestamp']-.01)==old)&(u>8)&(u<592)&(v>126)&(v<462)
        for x,y in zip(u[mask],v[mask]):
            cv2.circle(canvas,(x,y),1,color,-1)
    cv2.drawMarker(canvas,(218,286),(255,255,255),cv2.MARKER_CROSS,15,2)
    label('Current depth',28,110,(203,206,43))
    label(f"History  -{meta['age_s']:.2f} s" if meta['selected'] else 'No history',250,110,(67,174,255))
    label('Visual observations only   /   Fixed stair course',28,489,scale=.57)
    label('Strict physics check failed',28,519,(100,160,245))
    return canvas


def main(d,out):
    trace=json.loads((d/'vision/trace.json').read_text())
    rows=[r for r in trace if r['sequence']%12==1]
    cap=cv2.VideoCapture(str(d/'body.mp4'))
    fps=cap.get(cv2.CAP_PROP_FPS)
    cmd='ffmpeg -v error -n -f rawvideo -pix_fmt bgr24 -s 1560x540 -r 25 -i - -c:v libx264 -threads 4 -preset veryfast -crf 17 -pix_fmt yuv420p -movflags +faststart'.split()
    assert fps==25
    enc=subprocess.Popen(cmd+[str(out)],stdin=subprocess.PIPE)
    idx=0
    i=0
    view=panel(d,None)
    try:
        while True:
            ok,frame=cap.read()
            if not ok:break
            while idx<len(rows) and rows[idx]['timestamp']<=i/fps+.005:
                view=panel(d,rows[idx])
                idx+=1
            enc.stdin.write(np.hstack((frame,view)).tobytes())
            i+=1
    finally:
        cap.release()
        enc.stdin.close()
        code=enc.wait()
    assert code==0 and i==json.loads((d/'summary.json').read_text())['body_video_frames']
    print(i,idx)


if __name__=='__main__':
    main(Path(sys.argv[1]),Path(sys.argv[2]))
