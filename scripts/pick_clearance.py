"""Reconstruct minimum hand-to-object gaps from the independent physics streams."""
from pathlib import Path
import sys,json
import mujoco as mj
import numpy as np


def measure(run):
    audit=run/'physics_audit'
    model=mj.MjModel.from_binary_path(str(audit/'swept_model.mjb'))
    data=mj.MjData(model)
    labels=json.loads((audit/'schema.json').read_text())['geom_labels']
    def geom(name):
        i,=[i for i,label in enumerate(labels) if name in label]
        return i
    targets=[i for i,label in enumerate(labels) if '/TargetObject/' in label]
    palms=[geom('/'+s+'_rubber_hand/') for s in ('left','right')]
    order=json.loads((run/'evaluation.torque_schema.json').read_text())['joint_order']
    adr=[model.jnt_qposadr[model.joint('_World_envs_env_0_Robot_joints_'+n).id] for n in order]
    assert model.nq==43 and 'TargetObject' in model.joint(0).name and 'pelvis' in model.joint(1).name
    ankles=[model.body('_World_envs_env_0_Robot_'+s+'_ankle_roll_link').id for s in ('left','right')]
    err=0.
    rows=[]
    with (run/'evaluation.jsonl').open() as f,(audit/'contacts.jsonl').open() as g:
        for raw,contact in zip(f,g,strict=True):
            r=json.loads(raw)
            if r["timestamp"]<1:continue
            c=json.loads(contact)
            assert abs(c['timestamp']-r['timestamp'])<1e-7
            pose=c['object_pose_xyz_xyzw']
            data.qpos[:14]=np.r_[pose[:3],np.roll(pose[3:],1),r['base_position'],np.roll(r['base_quaternion_xyzw'],1)]
            data.qpos[adr]=r['joint_position']
            mj.mj_fwdPosition(model,data)
            err=max(err,float(np.max(np.linalg.norm(data.xpos[ankles]-r['ankle_position_world'],axis=1))))
            rows.append([r['timestamp']]+[min(mj.mj_geomDistance(model,data,i,target,2.,None) for target in targets) for i in palms])
    assert err<.001,err
    if not rows:
        print(run.name,"No samples after 1 s");return
    a=np.array(rows)
    result=dict(ankle_check_m=err,min_gap_m=a[:,1:].min(0).tolist(),end_gap_m=a[-1,1:].tolist(),
                closest_bilateral_m=float(a[:,1:].max(1).min()),from_s=a[0,0],to_s=a[-1,0])
    print(run.name,result)
    (run/'rubber_hand_clearance.json').write_text(json.dumps(result,indent=2))


if __name__=='__main__':
    for name in sys.argv[1:]:
        measure(Path(name))
