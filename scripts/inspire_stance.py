"""Fixed-foot reach and self-contact screen. No commands sent to the plant."""
import argparse
import json
from pathlib import Path
import sys

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from simulation.inspire_hands import articulated_g1


def screen(run,bench,drop,yaw,back,pitch,model=None,left_yaw=None,right_step=0.,samples=0,standby=0.,open_yaw=0.):
    with (run/'control.jsonl').open() as stream:
        row=next(r for r in map(json.loads,stream) if r.get('pick_phase')=='CLOSE')
    m=model if model is not None else articulated_g1()
    d=mj.MjData(m)
    order=m.actuator_trnid[:29,0]
    d.qpos[:7]=np.r_[row['estimate_position'],row['estimate_quaternion_wxyz']]
    d.qpos[m.jnt_qposadr[order]]=row['joint_position']
    center=np.array(row['detected_pick_position'])
    heading=np.arctan2(*(center[:2]-d.qpos[:2])[::-1])
    if left_yaw is None: left_yaw=yaw
    mj.mj_kinematics(m,d)
    sides=('left','right')
    feet=[d.body(s+'_ankle_roll_link') for s in sides]
    targets=[(f.xpos.copy(),R.from_matrix(f.xmat.reshape(3,3))) for f in feet]
    # Proposed final approach foothold, held fixed throughout manipulation.
    targets[1][0][:2]+=right_step*np.array([np.cos(heading),np.sin(heading)])
    d.joint("waist_pitch_joint").qpos[0]=pitch
    d.qpos[2]-=drop
    d.qpos[:2]-=back*np.array([np.cos(heading),np.sin(heading)])

    def fit(body,ids,pos,rot):
        adr=m.jnt_qposadr[ids]
        lo,hi=m.jnt_range[ids].T
        def geoms(name):
            return [int(g) for g in np.flatnonzero((m.geom_bodyid==m.body(name).id)&(m.geom_contype!=0))]
        pairs=[]
        if body.name=='left_wrist_yaw_link':
            pairs=[(a,b) for a in geoms('torso_link') for link in ('left_shoulder_yaw_link','left_shoulder_roll_link') for b in geoms(link)]
        def error(x):
            d.qpos[adr]=x
            mj.mj_kinematics(m,d)
            r=rot*R.from_matrix(body.xmat.reshape(3,3)).inv()
            if pairs:
                mj.mj_fwdPosition(m,d)
            barrier=[min(0.,mj.mj_geomDistance(m,d,a,b,.02,None)-.001) for a,b in pairs]
            return np.r_[body.xpos-pos,.12*r.as_rotvec(),barrier]
        q=np.clip(d.qpos[adr],lo+.02,hi-.02)
        bounds=(lo+.02,hi-.02)
        if pairs:
            q=least_squares(lambda x:error(x)[:6],q,bounds=bounds,max_nfev=100).x
        q=least_squares(error,q,bounds=bounds,max_nfev=100).x
        diff=error(q)
        return [1000*np.linalg.norm(diff[:3]),np.rad2deg(np.linalg.norm(diff[3:6])/.12)]

    ankle_errors=[fit(foot,order[6*i:6*i+6],*targets[i]) for i,foot in enumerate(feet)]
    source=np.load(bench/'motion.npz')
    poses=source['qpos']
    records=[]
    from scipy.spatial import ConvexHull
    times=np.linspace(.001,len(poses)*float(source['dt']),samples) if samples else (.1,.9,2.5,3.7,4.4,4.9,5.7,7.)
    sole=[i for i in range(m.ngeom) if '_cad_sole_' in m.geom(i).name and m.geom_type[i]==mj.mjtGeom.mjGEOM_SPHERE]
    for t in times:
        state=poses[round(t/float(source['dt']))-1]
        errors={}
        for i,side in enumerate(sides):
            turn=R.from_euler('z',heading+np.deg2rad(left_yaw if side=='left' else yaw))
            start=15 if side=='left' else 0
            arm=order[15+7*i:22+7*i]
            wrist=d.body(side+'_wrist_yaw_link')
            local=R.identity() if side=='right' else R.from_euler('x',.065)*R.from_quat([-.5,.5,-.5,.5])
            pos=center+turn.apply(state[start:start+3]-[0,0,.07])
            if side=='left':
                # Keep the extended fingertips clear until the cup has risen.
                u=np.clip((t-3.65)/1.15,0.,1.)
                local=R.from_euler("z",np.deg2rad(open_yaw)*(1.-u*u*(3.-2.*u)))*local
                pos+=turn.apply([0,standby*(1.-u*u*(3.-2.*u)),0])
            errors[side]=fit(wrist,arm,pos,turn*local)
            first=m.joint(side+'_thumb_1_joint').qposadr[0]
            d.qpos[first:first+12]=state[start+3:start+15]
        mj.mj_forward(m,d)
        contacts={}
        for c in d.contact:
            pair=' / '.join(m.body(m.geom_bodyid[g]).name for g in c.geom)
            contacts[pair]=max(contacts.get(pair,0.),-1000*c.dist)
        hull=ConvexHull(d.geom_xpos[sole,:2]).equations
        margin=-np.max(hull[:,:2]@d.subtree_com[0,:2]+hull[:,2])
        records.append(dict(t=t,com_margin_mm=1000*margin,wrists_mm_deg=errors,self_depth_mm=contacts,
                            com=d.subtree_com[0].tolist(),qpos=d.qpos.tolist()))
    result=dict(scope='sampled kinematics only',open_yaw_deg=open_yaw,standby_m=standby,right_step_m=right_step,waist_pitch=pitch,back_m=back,drop_m=drop,yaw_deg=yaw,left_yaw_deg=left_yaw,ankles_mm_deg=ankle_errors,
                mass_kg=m.body_mass.sum(),samples=records)
    if len(records)>1:
        states=np.array([r['qpos'] for r in records])
        peak=0.
        seconds=0.
        max_depth=0.
        min_margin=np.inf
        count=0
        worst_pair=None
        for i in range(1,len(records)):
            begin,end=np.rint(np.asarray(times[i-1:i+1])/float(source['dt'])).astype(int)
            duration=(end-begin)*float(source['dt'])
            if duration<=0:
                raise ValueError('Sample count exceeds available frames')
            peak=max(peak,float(np.max(abs(states[i,7:]-states[i-1,7:]))/duration))
            for k in range(begin if i==1 else begin+1,end+1):
                u=(k-begin)/(end-begin)
                d.qpos[:]=(1-u)*states[i-1]+u*states[i]
                mj.mj_fwdPosition(m,d)
                margin=-np.max(hull[:,:2]@d.subtree_com[0,:2]+hull[:,2])
                min_margin=min(min_margin,margin)
                count+=1
                if d.ncon:
                    seconds+=float(source['dt'])
                for c in d.contact:
                    if -c.dist>max_depth:
                        max_depth=-c.dist
                        worst_pair=[m.body(m.geom_bodyid[g]).name for g in c.geom]
        result['interpolation']=dict(frames=count,dt_s=float(source['dt']),max_depth_m=max_depth,
            contact_duration_s=seconds,worst_pair=worst_pair,min_com_margin_m=min_margin,
            peak_joint_speed_rad_s=peak)
        print(result['interpolation'])
    if model is not None:
        return result
    suffix=f'_standby{round(standby*1000)}' if standby else ''
    if open_yaw:
        suffix+=f'_open{open_yaw:g}'
    dest=bench/f'stance_{round(drop*1000)}_{yaw:g}_{round(back*1000)}_{pitch:g}_{left_yaw:g}_step{round(right_step*1000)}_{len(times)}{suffix}.json'
    dest.write_text(json.dumps(result,indent=2))
    print(dest, np.round(ankle_errors,2))
    print('maximum wrist errors by side',np.max([list(r['wrists_mm_deg'].values()) for r in records],axis=0))
    print('min COM margin mm',min(r['com_margin_mm'] for r in records),
          'max self overlap mm',max(max(r['self_depth_mm'].values(),default=0.) for r in records))


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('run',type=Path)
    p.add_argument('bench',type=Path)
    p.add_argument('--drop',type=float,default=.12)
    p.add_argument('--yaw',type=float,default=40.)
    p.add_argument('--back',type=float,default=0.)
    p.add_argument('--pitch',type=float,default=.49)
    p.add_argument('--left-yaw',type=float)
    p.add_argument('--right-step',type=float,default=0.)
    p.add_argument('--samples',type=int,default=0)
    p.add_argument('--standby',type=float,default=0.)
    p.add_argument('--open-yaw',type=float,default=0.)
    a=p.parse_args()
    screen(a.run,a.bench,a.drop,a.yaw,a.back,a.pitch,left_yaw=a.left_yaw,right_step=a.right_step,samples=a.samples,standby=a.standby,open_yaw=a.open_yaw)
