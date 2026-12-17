"""Floating G1 contact diagnostic using a sampled posture reference and free cup."""
import argparse
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import mujoco as mj
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import nnls
from simulation.inspire_hands import articulated_g1
from visual_runtime.inspire_grip import InspireGrip, ramp


def retarget(m, samples, offset, lower):
    """Refine both wrist poses on the reference model using measured rim displacement."""
    from scipy.spatial.transform import Rotation
    ref=mj.MjData(m)
    J=np.zeros((6,m.nv))
    path=[]
    for sample in samples:
        ref.qpos[:60]=sample['qpos']
        blend=ramp(sample['t'],.29,.45)
        for side,start in [('left',15),('right',22)]:
            joints=m.actuator_trnid[start:start+7,0]
            qi=m.jnt_qposadr[joints]
            vi=m.jnt_dofadr[joints]
            lo,hi=m.jnt_range[joints].T
            body=m.body(side+'_wrist_yaw_link').id
            mj.mj_kinematics(m,ref)
            target=ref.xpos[body]+blend*(offset+[0,0,-lower if side=='right' else 0])
            aim=Rotation.from_matrix(ref.xmat[body].reshape(3,3))
            for _ in range(8):
                mj.mj_kinematics(m,ref)
                mj.mj_comPos(m,ref)
                mj.mj_jacBody(m,ref,J[:3],J[3:],body)
                error=(aim*Rotation.from_matrix(ref.xmat[body].reshape(3,3)).inv()).as_rotvec()
                delta=np.r_[target-ref.xpos[body],.15*error]
                if np.linalg.norm(delta)<1e-5:
                    break
                local=J[:,vi].copy()
                local[3:]*=.15
                step=local.T@np.linalg.solve(local@local.T+.0001*np.eye(6),delta)
                ref.qpos[qi]=np.clip(ref.qpos[qi]+step,lo+.01,hi-.01)
        path.append(ref.qpos[:60].copy())
    return CubicSpline([s['t'] for s in samples],path)


def run(args):
    with (args.run/'control.jsonl').open() as f:
        row=next(r for r in map(json.loads,f) if r.get('pick_phase')=='CLOSE')
    samples=json.loads(args.stance.read_text())['samples']
    prior=np.array(row['detected_pick_position'])
    scene_xy=prior[:2]+[args.dx,args.dy]
    m=articulated_g1(table_xy=prior[:2])
    d=mj.MjData(m)
    d.qpos[m.jnt_qposadr[m.body("cup").jntadr[0]]:][:2]=scene_xy
    ref=mj.MjData(m)
    joints=m.actuator_trnid[:29,0]
    qi=m.jnt_qposadr[joints]
    vi=m.jnt_dofadr[joints]
    # Reference support forces reproduce static vertical force and roll/pitch moments.
    feet=[i for i in range(m.ngeom) if '_cad_sole_' in m.geom(i).name and m.geom_type[i]==mj.mjtGeom.mjGEOM_SPHERE]
    feed=[]
    transfer=[]
    for s in samples:
        ref.qpos[:60]=s['qpos']
        mj.mj_forward(m,ref)
        jac=np.zeros((3,m.nv))
        rows=[]
        for i in feet:
            mj.mj_jacGeom(m,ref,jac,None,i)
            rows.append(jac[2].copy())
        J=np.array(rows)
        forces=nnls(np.vstack([J[:,:6].T,.001*np.eye(len(J))]),np.r_[ref.qfrc_bias[:6],np.zeros(len(J))])[0]
        tau=(ref.qfrc_bias-J.T@forces)[vi]
        rot=np.zeros_like(jac)
        mj.mj_jacBody(m,ref,jac,rot,m.body('left_palm_force_sensor').id)
        axis=ref.body('left_wrist_yaw_link').xmat.reshape(3,3)[:,2]
        ids=vi[15:22]
        delta=np.linalg.lstsq(np.vstack([jac[:,ids],rot[:,ids]]),np.r_[np.zeros(3),args.tip*axis],rcond=.001)[0]
        corrected=np.array(s['qpos'])
        corrected[qi[15:22]]+=ramp(s['t'],3.8,1.)*delta
        s['qpos']=corrected
        distribution=np.zeros(29)
        distribution[15:22]=jac[2,vi[15:22]]
        tau[15:22]+=args.support*ramp(s['t'],5.4,.45)*jac[2,vi[15:22]]
        mj.mj_jacBody(m,ref,jac,None,m.body("right_palm_force_sensor").id)
        tau[22:29]-=args.unload*ramp(s["t"],5.6,.55)*jac[2,vi[22:29]]
        distribution[22:29]=-jac[2,vi[22:29]]
        transfer.append(distribution)
        feed.append(tau)
    times=[s['t'] for s in samples]
    posture=CubicSpline(times,[s['qpos'] for s in samples])
    bias=CubicSpline(times,feed)
    allocation=CubicSpline(times,transfer)
    correction=filtered=0.
    pad=m.sensor('support_pad').adr[0]
    fingers=[m.sensor('right_'+digit+'_'+str(j)).adr[0] for digit in ('index','middle','ring','little') for j in (1,2)]
    d.qpos[:60]=samples[0]['qpos']
    kp=np.array([500,500,350,650,350,300]*2+[500]*3+[180,180,140,120,35,35,35]*2)
    kd=np.array([25,25,15,28,10,8]*2+[18]*3+[7,7,5,4,1,1,1]*2)
    grip=InspireGrip(.1,[m.actuator(i).name for i in range(35,41)],0.)
    labels=[m.body(i).name for i in m.geom_bodyid]
    history=[]
    poses=[]
    from visual_runtime.cup import cup_from_depth
    offset=np.zeros(3)
    detections=[]
    trajectory=[]
    args.out.mkdir(parents=True,exist_ok=True)
    if args.vision:
        renderer=mj.Renderer(m,240,320)
        focal=120/np.tan(np.deg2rad(m.cam_fovy[0]/2))
        k=np.array([[focal,0,159.5],[0,focal,119.5],[0,0,1.]])
        ref.qpos[:60]=samples[0]['qpos']
        mj.mj_forward(m,ref)
        foot=ref.body('left_ankle_roll_link')
        anchor=foot.xpos.copy()
    for step in range(8000):
        t=step*.001
        desired=posture(t)[qi]
        if args.vision and step in (150,220,290):
            renderer.update_scene(d,camera='ego')
            renderer.disable_depth_rendering()
            rgb=renderer.render()
            renderer.enable_depth_rendering()
            depth=renderer.render()
            # Fixed foot odometry, joint encoders and IMU orientation.
            ref.qpos[3:60]=d.qpos[3:60]
            mj.mj_forward(m,ref)
            pose=np.eye(4)
            pose[:3,:3]=ref.cam_xmat[0].reshape(3,3)@np.diag([1,-1,-1])
            pose[:3,3]=ref.cam_xpos[0]+anchor-foot.xpos
            measured=cup_from_depth(rgb,depth,k,pose,prior)
            np.savez_compressed(args.out/f'ego_{step}.npz',rgb=rgb,depth=depth,k=k,pose=pose)
            if measured is not None:
                detections.append(measured.tolist())
            if step==290:
                renderer.close()
                if len(detections)<2:
                    raise RuntimeError('Insufficient rim measurements')
                offset[:2]=np.median(detections,axis=0)[:2]-prior[:2]
                print('vision correction',offset)
                if args.refine:
                    posture=retarget(m,samples,offset,args.lower)
        if args.vision and not args.refine and step>=290:
            ref.qpos[:60]=posture(t)
            mj.mj_kinematics(m,ref)
            mj.mj_comPos(m,ref)
            for side,arm in [('left',slice(15,22)),('right',slice(22,29))]:
                mj.mj_jacBody(m,ref,jac,rot,m.body(side+'_wrist_yaw_link').id)
                desired[arm]+=ramp(t,.29,.45)*np.linalg.lstsq(np.vstack([jac[:,vi[arm]],rot[:,vi[arm]]]),np.r_[offset+[0,0,-args.lower if side=="right" else 0],np.zeros(3)],rcond=.001)[0]
        trajectory.append(d.qpos.copy())
        d.ctrl[:29]=bias(t)+kp*(desired-d.qpos[qi])+kd*(posture(t,1)[qi]-d.qvel[vi])
        filtered+=.025*(d.sensordata[pad]-filtered)
        if args.touch and t>5.7:
            correction=np.clip(correction+.001*np.clip(5*(1.55-filtered),-2.,2.),-1.5,2.)
            d.ctrl[:29]+=allocation(t)*correction
        d.ctrl[35:41]=grip.update(t,.001,d.sensordata[fingers],0.)[1]
        mj.mj_step(m,d)
        wall=palm=table_contact=0.
        digits=np.zeros(5)
        for i,c in enumerate(d.contact):
            g,h=c.geom
            if 'cup' not in (labels[g],labels[h]):
                if 'table' in (m.geom(g).name,m.geom(h).name):
                    table_contact=max(table_contact,-c.dist)
                continue
            hand,part,sign=(g,h,1) if labels[h]=='cup' else (h,g,-1)
            force=np.zeros(6)
            mj.mj_contactForce(m,d,i,force)
            if labels[hand].startswith('right_') and m.geom(part).name.startswith('Wall'):
                wall+=force[0]
                for index,name in enumerate(('thumb','index','middle','ring','little')):
                    if name in labels[hand]:
                        digits[index]+=force[0]
            if m.geom(hand).name=='left_palm_segment_3' and m.geom(part).name=='Base':
                palm+=sign*(c.frame.reshape(3,3).T@force[:3])[2]
        history.append([t,d.qpos[2],*d.qpos[60:63],wall,palm,table_contact,np.max(abs(desired-d.qpos[qi])),*digits])
        if step%10==0:
            poses.append(d.qpos.copy())
        if d.qpos[2]<.45 or not np.isfinite(d.qpos).all():
            break
    a=np.array(history)
    args.out.mkdir(parents=True,exist_ok=True)
    np.savetxt(args.out/'plant.csv',a,delimiter=',',header='time,base_z,cup_x,cup_y,cup_z,right_wall_normal,left_palm_z,table_depth,tracking_rad,thumb,index,middle,ring,little')
    np.savez_compressed(args.out/'plant.npz',qpos=poses,dt=.01,xy=prior[:2])
    np.savez_compressed(args.out/'audit.npz',qpos=trajectory,xy=prior[:2],detections=detections,offset=offset)
    print(len(a),a[-1000:,4:].mean(0).round(3),a[-1000:,6].min(),(a[-1000:,9:].min(1)>.05).sum())


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ['run','stance','out']:
        p.add_argument(name,type=Path)
    p.add_argument('--support',type=float,default=1.65)
    p.add_argument('--tip',type=float,default=.04)
    p.add_argument("--unload",type=float,default=0.)
    p.add_argument('--vision',action='store_true')
    p.add_argument('--dx',type=float,default=0.)
    p.add_argument('--dy',type=float,default=0.)
    p.add_argument('--lower',type=float,default=0.)
    p.add_argument('--refine',action='store_true')
    p.add_argument('--touch',action='store_true')
    run(p.parse_args())
