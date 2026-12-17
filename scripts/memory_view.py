"""Synchronized original camera plus sparse, timestamped live memory snapshots."""
import cv2
import numpy as np
import json
from pathlib import Path
import sys

d=Path(sys.argv[1])
trace=json.loads((d/'vision/trace.json').read_text())
cap=cv2.VideoCapture(str(d/'body.mp4'))
panels=[]
for t in (8.,22.,31.):
    rows=[r for r in trace if abs(r['timestamp']-t)<3 and r['sequence']%12==1 and r['terrain_memory'][1]['age_s']]
    r=max(rows,key=lambda a:a['terrain_memory'][1]['below_view']*a['terrain_memory'][1]['age_s'])
    pts=np.load(d/'vision'/f"terrain_memory_{r['sequence']:06d}.npz")['camera_1']
    meta=r['terrain_memory'][1]
    cap.set(cv2.CAP_PROP_POS_FRAMES,round(r['timestamp']*25))
    ok,body=cap.read()
    assert ok
    canvas=np.full((310,1050,3),(32,24,17),np.uint8)
    canvas[20:290,:480]=cv2.resize(body,(480,270))
    cv2.putText(canvas,f"G1    {r['timestamp']:.2f} s",(12,281),0,.57,(255,255,255),2,cv2.LINE_AA)
    T=np.array(r['T_odom_base_predicted'])
    rel=(pts[:,:3]-T[:3,3])
    u=np.rint(655+rel[:,0]*240).astype(int)
    v=np.rint(163-rel[:,1]*240).astype(int)
    for old,color in [(True,(67,174,255)),(False,(203,206,43))]:
        mask=((pts[:,3]<r['timestamp']-.01)==old)&(u>500)&(u<1040)&(v>48)&(v<303)
        for x,y in zip(u[mask],v[mask]):
            cv2.circle(canvas,(x,y),1,color,-1)
    cv2.drawMarker(canvas,(655,163),(255,255,255),cv2.MARKER_CROSS,15,2)
    cv2.putText(canvas,'Current',(510,31),0,.62,(203,206,43),1,cv2.LINE_AA)
    cv2.putText(canvas,f"History  -{meta['age_s']:.2f} s",(638,31),0,.62,(67,174,255),1,cv2.LINE_AA)
    cv2.putText(canvas,'Top view  +X >',(870,31),0,.54,(220,220,220),1,cv2.LINE_AA)
    panels.append(canvas)
cap.release()
cv2.imwrite(sys.argv[2],np.vstack(panels))
