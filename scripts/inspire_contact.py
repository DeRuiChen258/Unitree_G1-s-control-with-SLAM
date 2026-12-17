"""Isolated wrist-stage experiment. Not a whole-body or vision acceptance run."""
import argparse
import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import mujoco as mj
import numpy as np
from simulation.inspire_hands import contact_scene
from visual_runtime.inspire_wrap import DIGITS
from visual_runtime.inspire_grip import InspireGrip


def run(a):
    m = contact_scene(a.diameter,a.mu)
    d = mj.MjData(m)
    left_weight = m.body_subtreemass[m.body('left_stage').id]*9.81
    grip = InspireGrip(a.diameter,[m.actuator(i).name for i in range(3,9)],left_weight,
                       trim_xy=(a.dx,a.dy),thumb=a.thumb,curl=a.curl,inner=a.inner,
                       force=a.force,gain=a.gain,left_x=a.left_x,left_y=a.left_y,support=a.support)
    reference = np.array([0.,0.,.07])
    for key,q in grip.angles.items():
        d.joint(key).qpos[0] = q if 'thumb' in key else 0.
    for key in ('right','left'):
        start = reference+(grip.right+grip.offset if key=='right' else grip.left)
        for axis,value in zip('xyz',start):
            d.joint(key+'_'+axis).qpos[0] = value
    names = [m.body(i).name for i in m.geom_bodyid]
    cup_id = m.body('cup').id
    base = m.geom('Base').id
    force = np.zeros(6)
    rows = []
    states = []
    collisions = {}
    pad_id = m.body('left_palm_force_sensor').id
    for step in range(8000):
        t = d.time
        right, fingers, left = grip.update(t,m.opt.timestep,d.sensordata[4:],d.actuator_force[11])
        d.ctrl[:3] = reference + right + [0,0,.002]
        d.ctrl[3:9] = fingers
        d.ctrl[9:12] = reference + left + [0,0,left_weight/5000]
        mj.mj_step(m,d)
        states.append(d.qpos.copy())
        load = np.zeros(5)
        right_z = palm_z = other_z = table_z = depth = 0.
        axis=d.xmat[cup_id].reshape(3,3)[:,2]
        origin=d.xpos[cup_id]
        pad_distance = 0.
        for i,c in enumerate(d.contact):
            g,h = c.geom
            if names[g]!='cup' and names[h]!='cup':
                key=names[g]+' / '+names[h]
                collisions[key]=max(collisions.get(key,0.),-float(c.dist))
                continue
            hand,part,sign = (g,h,1) if names[h]=='cup' else (h,g,-1)
            mj.mj_contactForce(m,d,i,force)
            f = sign*c.frame.reshape(3,3).T@force[:3]
            name=names[hand]
            if name=='world':
                table_z+=f[2]
                continue
            depth=max(depth,-c.dist)
            if name.startswith('right'):
                right_z+=f[2]
                if part!=base and (c.pos-origin)@axis<.07 and sign*c.frame[:3]@(origin-c.pos+axis*((c.pos-origin)@axis))>0:
                    for k,digit in enumerate(DIGITS[:5]):
                        if digit in name:
                            load[k]+=force[0]
            elif part==base and (m.geom(hand).name=='left_palm_segment_3' or name=='left_palm_force_sensor') and sign*c.frame[:3]@axis>.8 and abs((c.pos-origin)@axis+.07)<.002:
                distance=np.linalg.norm(c.pos-d.xpos[pad_id])
                if distance<.03:
                    palm_z+=f[2]
                    pad_distance=max(pad_distance,distance)
                else:
                    other_z+=f[2]
            else:
                other_z+=f[2]
        gap=origin[2]-.07*abs(axis[2])-a.diameter/2*np.linalg.norm(axis[:2])
        rows.append([t,*origin,gap,np.degrees(np.arccos(np.clip(axis[2],-1,1))),*load,right_z,palm_z,other_z,table_z,depth,pad_distance])
    rows=np.array(rows)
    a.output.mkdir(exist_ok=True,parents=True)
    np.savez_compressed(a.output/'motion.npz',qpos=states,dt=m.opt.timestep,diameter=a.diameter,mu=a.mu)
    header='time,x,y,z,gap,tilt_deg,thumb,index,middle,ring,little,right_z,palm_z,other_z,table_z,depth,pad_distance'
    np.savetxt(a.output/'loads.csv',rows,delimiter=',',header=header,fmt='%.8g')
    valid = ((rows[:,4]>.05) & (rows[:,6:11].min(1)>.05) & (rows[:,12]>=1.) &
             (rows[:,14]<.01) & (rows[:,15]<.004))
    breaks = np.flatnonzero(np.r_[False,valid,False][1:] != np.r_[False,valid,False][:-1])
    longest = int(np.max(breaks[1::2]-breaks[::2],initial=0))
    stats=dict(continuous_s=longest*m.opt.timestep,peak_thumb_N=rows[:,6].max(),
               force_per_finger_N=grip.force,parameters={k:v for k,v in vars(a).items() if k!='output'},scope='isolated dynamic hand bench',mu=a.mu,diameter=a.diameter,
               peak_gap_m=rows[:,4].max(),final_gap_m=rows[-1,4],peak_depth_m=rows[:,15].max(),
               collisions_m=collisions,final_means=dict(zip(header.split(','),rows[-1000:].mean(0))))
    (a.output/'summary.json').write_text(json.dumps(stats,indent=2))
    print(json.dumps(stats))


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('output',type=Path)
    p.add_argument('--mu',type=float,default=1000.)
    p.add_argument('--diameter',type=float,default=.1)
    p.add_argument('--thumb',type=float,default=.06)
    p.add_argument('--curl',type=float,default=.06)
    p.add_argument('--support',type=float,default=.058)
    p.add_argument('--left-x',type=float)
    p.add_argument('--left-y',type=float)
    p.add_argument('--inner',type=float,default=.06)
    p.add_argument('--force',type=float)
    p.add_argument('--gain',type=float,default=.1)
    p.add_argument('--dx',type=float,default=.002)
    p.add_argument('--dy',type=float,default=.002)
    run(p.parse_args())
