"""Offline own-robot FK/dynamics validation against a saved imported model.

This tool is never imported by an online controller. It supplies its own seeded
configurations, velocities and base poses; it does not replay episode truth.
"""
import argparse
import hashlib
import json
from pathlib import Path
import mujoco as mj
import numpy as np
import visual_control as native
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[1]


def match(model,kind,suffix):
    count=model.nbody if kind==mj.mjtObj.mjOBJ_BODY else model.njnt
    ids=[i for i in range(count) if (mj.mj_id2name(model,kind,i) or '').endswith('_'+suffix)]
    if len(ids)!=1:raise ValueError(f'Expected one imported own-robot {suffix}, found {len(ids)}')
    return ids[0]


def validate(reference,configurations=12,seed=1337):
    own_path=ROOT/'assets/generated/g1_cad_dynamics.xml';reference=Path(reference)
    own=mj.MjModel.from_xml_path(str(own_path));physical=mj.MjModel.from_binary_path(str(reference))
    d=mj.MjData(own);r=mj.MjData(physical)
    implementation=native.RigidModel(str(own_path))
    pelvis=mj.mj_name2id(own,mj.mjtObj.mjOBJ_BODY,'pelvis');reference_pelvis=match(physical,mj.mjtObj.mjOBJ_BODY,'pelvis')
    root=int(own.body_jntadr[pelvis]);reference_root=int(physical.body_jntadr[reference_pelvis])
    if own.jnt_type[root]!=mj.mjtJoint.mjJNT_FREE or physical.jnt_type[reference_root]!=mj.mjtJoint.mjJNT_FREE:
        raise ValueError('Both robot bases must be floating')
    pairs=[];coordinates=list(range(physical.jnt_dofadr[reference_root],physical.jnt_dofadr[reference_root]+6))
    for j in range(own.njnt):
        if j==root:continue
        name=mj.mj_id2name(own,mj.mjtObj.mjOBJ_JOINT,j);k=match(physical,mj.mjtObj.mjOBJ_JOINT,name)
        if own.jnt_type[j]!=mj.mjtJoint.mjJNT_HINGE or physical.jnt_type[k]!=mj.mjtJoint.mjJNT_HINGE:raise ValueError('Own G1 joint type differs')
        pairs.append((j,k,name));coordinates.append(int(physical.jnt_dofadr[k]))
    bodies=[(i,match(physical,mj.mjtObj.mjOBJ_BODY,mj.mj_id2name(own,mj.mjtObj.mjOBJ_BODY,i))) for i in range(1,own.nbody)]
    rng=np.random.default_rng(seed);records=[]
    for sample in range(configurations):
        d.qpos[:]=own.qpos0;r.qpos[:]=physical.qpos0;d.qvel[:]=0.;r.qvel[:]=0.
        xyz=np.array([0.,0.,.8]) if sample==0 else rng.uniform([-.1,-.1,.7],[.1,.1,.9])
        quat=np.array([1.,0,0,0]) if sample==0 else Rotation.from_rotvec(rng.uniform(-.2,.2,3)).as_quat()[[3,0,1,2]]
        velocity=np.zeros(6) if sample==0 else rng.uniform(-.5,.5,6)
        for model,data,j in [(own,d,root),(physical,r,reference_root)]:
            q=int(model.jnt_qposadr[j]);v=int(model.jnt_dofadr[j]);data.qpos[q:q+7]=np.r_[xyz,quat];data.qvel[v:v+6]=velocity
        angles=[];rates=[]
        for j,k,name in pairs:
            lower=max(own.jnt_range[j,0],physical.jnt_range[k,0],-.35);upper=min(own.jnt_range[j,1],physical.jnt_range[k,1],.35)
            q=0. if sample==0 else float(rng.uniform(lower,upper));v=0. if sample==0 else float(rng.uniform(-3.,3.))
            d.qpos[own.jnt_qposadr[j]]=q;r.qpos[physical.jnt_qposadr[k]]=q
            d.qvel[own.jnt_dofadr[j]]=v;r.qvel[physical.jnt_dofadr[k]]=v;angles.append(q);rates.append(v)
        for model,data in [(own,d),(physical,r)]:mj.mj_fwdPosition(model,data);mj.mj_fwdVelocity(model,data)
        a=np.zeros((own.nv,own.nv));b=np.zeros((physical.nv,physical.nv));mj.mj_fullM(own,d,a);mj.mj_fullM(physical,r,b);b=b[np.ix_(coordinates,coordinates)]
        bias=d.qfrc_bias-d.qfrc_passive;reference_bias=(r.qfrc_bias-r.qfrc_passive)[coordinates]
        joint_values={name:(angle,rate) for (_,_,name),angle,rate in zip(pairs,angles,rates)}
        implementation.update(xyz,quat,velocity[:3],velocity[3:],
            np.array([joint_values[name][0] for name in implementation.names]),
            np.array([joint_values[name][1] for name in implementation.names]))
        records.append({'configuration':sample,'joint_positions_rad':angles,'joint_velocities_radps':rates,
            'max_body_position_error_m':max(float(np.linalg.norm(d.xpos[i]-r.xpos[k])) for i,k in bodies),
            'max_body_rotation_matrix_error':max(float(np.linalg.norm(d.xmat[i]-r.xmat[k])) for i,k in bodies),
            'mass_matrix_relative_error':float(np.linalg.norm(a-b)/np.linalg.norm(b)),
            'mass_matrix_max_abs_error':float(abs(a-b).max()),'max_bias_error_N_or_Nm':float(abs(bias-reference_bias).max()),
            'native_mass_matrix_max_abs_error':float(abs(implementation.mass_matrix()-a).max()),
            'native_bias_max_abs_error':float(abs(implementation.bias()-bias).max()),
            'native_body_position_max_error':max(float(np.linalg.norm(implementation.body_position(implementation.body_id(mj.mj_id2name(own,mj.mjtObj.mjOBJ_BODY,i)))-d.xpos[i])) for i,_ in bodies)})
    checks={'whole_body_position_within_3um':all(x['max_body_position_error_m']<3e-6 for x in records),
        'whole_body_rotation_matrix_error_below_3e6':all(x['max_body_rotation_matrix_error']<3e-6 for x in records),
        'mass_matrix_relative_error_below_1e5':all(x['mass_matrix_relative_error']<1e-5 for x in records),
        'dynamic_bias_error_below_5e4':all(x['max_bias_error_N_or_Nm']<5e-4 for x in records),
        'native_mass_matches_independent_forward':all(x['native_mass_matrix_max_abs_error']<1e-10 for x in records),
        'native_bias_matches_independent_forward':all(x['native_bias_max_abs_error']<1e-10 for x in records),
        'native_fk_matches_independent_forward':all(x['native_body_position_max_error']<1e-10 for x in records)}
    return {'scope':__doc__,'reference_model':str(reference.resolve()),'reference_sha256':hashlib.sha256(reference.read_bytes()).hexdigest(),
        'own_model_sha256':hashlib.sha256(own_path.read_bytes()).hexdigest(),
        'native_binary_sha256':hashlib.sha256(Path(native.__file__).read_bytes()).hexdigest(),'seed':seed,'joint_order':[p[2] for p in pairs],
        'configurations':records,'checks':checks,'pass':all(checks.values())}


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--reference-model',required=True,type=Path);p.add_argument('--output',required=True,type=Path)
    p.add_argument('--configurations',type=int,default=12);a=p.parse_args()
    if a.configurations<2:p.error('At least zero and nonzero configurations are required')
    result=validate(a.reference_model,a.configurations);a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(result,indent=2))
    print(json.dumps({'pass':result['pass'],'checks':result['checks'],'max_bias_error':max(x['max_bias_error_N_or_Nm'] for x in result['configurations'])}));raise SystemExit(not result['pass'])
