"""Offline geometry checks on each pre-integration state of the G1 cup trial."""
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import mujoco as mj
import numpy as np
from simulation.inspire_hands import articulated_g1


def audit(run):
    trace=np.load(run/'audit.npz')
    m=articulated_g1(table_xy=trace['xy'],audit=True)
    d=mj.MjData(m)
    labels=[m.body(i).name for i in m.geom_bodyid]
    bore=m.geom('bore').id
    hand=[g for g,n in enumerate(labels) if n.startswith('right_') and any(
        k in n for k in ('index','thumb','middle','little','ring'))]
    rows=[]
    for q in trace['qpos']:
        d.qpos[:]=q
        mj.mj_fwdPosition(m,d)
        origin=d.body('cup').xpos
        axis=d.body('cup').xmat.reshape(3,3)[:,2]
        gap=origin[2]-.5-.07*abs(axis[2])-.05*np.linalg.norm(axis[:2])
        clearance=min(mj.mj_geomDistance(m,d,g,bore,.03,None) for g in hand)
        feet=set()
        palm=0
        penetration=self_depth=table=0.
        for c in d.contact:
            g,h=c.geom
            if labels[g]=='cup':
                g,h=h,g
            if labels[h]=='cup' and labels[g]!='world':
                penetration=max(penetration,-c.dist)
                if m.geom(g).name=='left_palm_segment_3' and m.geom(h).name=='Base':
                    local=(c.pos-origin)@axis
                    if abs(local+.07)<.002 and abs(c.frame[:3]@axis)>.8 and np.linalg.norm(c.pos-d.body('left_palm_force_sensor').xpos)<.03:
                        palm=1
            elif 'world' not in (labels[g],labels[h]):
                self_depth=max(self_depth,-c.dist)
            elif 'cup' not in (labels[g],labels[h]):
                if 'table' in (m.geom(g).name,m.geom(h).name):
                    table=max(table,-c.dist)
                if 'floor' in (m.geom(g).name,m.geom(h).name):
                    for i in (g,h):
                        if '_cad_sole_' in m.geom(i).name:
                            feet.add(labels[i])
        rows.append([gap,clearance,penetration,self_depth,table,palm,len(feet)])
    a=np.array(rows)
    f=np.loadtxt(run/'plant.csv',delimiter=',',skiprows=1)
    ok=(a[:,0]>.05)&(a[:,1]>0)&(a[:,2]<.004)&(a[:,5]==1)&(a[:,6]==2)&(f[:,6]>1)&(f[:,9:].min(1)>.05)
    edges=np.flatnonzero(np.diff(np.r_[False,ok,False]))
    result=dict(samples=len(a),min_bore_m=a[:,1].min(),peak_hand_depth_m=a[:,2].max(),
                peak_self_depth_m=a[:,3].max(),peak_table_depth_m=a[:,4].max(),
                no_double_contact_steps=int((a[:,6]<2).sum()),final_gap_m=a[-1,0],
                longest_combined_s=float(np.max(edges[1::2]-edges[::2],initial=0)*.001),
                final_palm_N=f[-1000:,6].mean())
    (run/'geometry.json').write_text(json.dumps(result,indent=2))
    print(run,result)


if __name__=='__main__':
    for arg in sys.argv[1:]:
        audit(Path(arg))
