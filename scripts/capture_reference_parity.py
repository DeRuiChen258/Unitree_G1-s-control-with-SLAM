"""Freeze legacy inference behavior before extracting controller-free engines.

This is an offline numerical fixture, never a physical trial or task result.
Legacy classes have no simulator handle. Their observation method is replaced
with recorded allowed proprioception; navigation is held at a declared command.
"""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import visual_control as native
from visual_runtime.fast_policy import FastPolicyBaseline
from visual_runtime.hiking_policy import HikingBaseline


def capture(data_run,snapshot_run,output,frames=40):
    if output.exists():raise FileExistsError(output)
    provenance=json.loads((snapshot_run/'launch_provenance.json').read_text())
    sources={}
    for name in ['python/visual_runtime/fast_policy.py','python/visual_runtime/hiking_policy.py']:
        sha=hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
        if sha!=provenance['source_and_binary_sha256'][name]:raise ValueError('Legacy source changed; use its pinned archive: '+name)
        sources[name]=sha
    control={round(x['timestamp'],6):x for x in (json.loads(l) for l in (data_run/'control.jsonl').open())}
    proprio={round(x['timestamp'],6):x for x in (json.loads(l) for l in (data_run/'proprioception.jsonl').open())}
    depths=[]
    with (data_run/'policy_depth.bin').open('rb') as f:
        for k in range(frames):
            header=f.read(16);payload=f.read(36*64*4)
            if len(header)!=16 or len(payload)!=36*64*4:raise ValueError('Truncated real policy depth')
            struct.unpack('<dQ',header)
            depths.append(np.frombuffer(payload,dtype='<f4').reshape(36,64).copy())
    cfg=json.loads((ROOT/'configs/fastwalk_actor.json').read_text());names=cfg['actor_joint_names']
    model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'))
    order=[model.names.index(x) for x in names];caps=np.max(abs(model.motor_limits()),axis=1)[order]
    baselines={'fast':FastPolicyBaseline(names,caps,.02,1.1),'hike':HikingBaseline(names,caps,.02,.25)}
    for c in baselines.values():
        c.clear_corridor=lambda state,now:True;c.navigate=lambda state,now:None
        c.tracking_valid=True;c.navigation_valid=True;c.goal_distance=None;c.corridor_diagnostic={'reason':'offline_fixture'}
    keys=['time','q','dq','base_rotation','root_gyro','torso_rotation','torso_gyro','depth']
    keys += [name+'_'+field for name in baselines for field in ['command','observation','position','kp','kd']]
    records={k:[] for k in keys}
    for k in range(frames):
        now=round(k*.02,6);row=control[now];packet=proprio[now]
        q=np.array(row['joint_position']);dq=np.array(row['joint_velocity']);quat=np.array(row['estimate_quaternion_wxyz'])
        base=np.array(row['estimate_position']);vel=np.array(row['estimate_velocity']);gyro=np.array(packet['imu_gyro'])
        R=Rotation.from_quat(quat[[1,2,3,0]]).as_matrix()
        for key,value in [('time',now),('q',q),('dq',dq),('base_rotation',R),('root_gyro',gyro),('depth',depths[k])]:records[key].append(value)
        for label,c in baselines.items():
            c.model.update(base,quat,vel,gyro,q,dq);state=c.model.state()
            estimate=SimpleNamespace(position=base,quaternion_wxyz=quat,velocity=vel)
            contacts=np.ones(2,np.int32);loads=np.ones(2)*state.mass*9.81/2
            observation=(now,q,dq,contacts,loads,contacts,estimate,state)
            c._observe=lambda packet,observation=observation:observation;c.vision_timestamp=now
            if label=='hike':
                c.consume_depth(depths[k],now,k+1);c.yaw_command=.1*np.sin(k*.1)
                body=c.model.torso();Rt=c.model.rotation(body)
                wt=Rt.T@(c.model.jacobian(body,c.model.body_position(body),True)@c.model.generalized_velocity())
                records['torso_rotation'].append(Rt);records['torso_gyro'].append(wt)
            c.update({'imu_gyro':gyro})
            if label=='fast':
                history=np.stack(c.history)
                obs=np.concatenate([history[:,a:b].ravel() for a,b in [(0,3),(3,6),(6,9),(9,38),(38,67),(67,96),(96,98)]])
            else:obs=np.array(c.plan_trace[-1]['actor_input'],np.float32)
            records[label+'_command'].append([c.command,0.,c.yaw_command if label=='hike' else 0.])
            records[label+'_observation'].append(obs);records[label+'_position'].append(c.joint_target[c.model_to_actor].copy())
            records[label+'_kp'].append(c.kp[c.model_to_actor].copy());records[label+'_kd'].append(c.kd[c.model_to_actor].copy())
    output.mkdir(parents=True);npz=output/'legacy_v1.npz'
    np.savez_compressed(npz,**{k:np.asarray(v) for k,v in records.items()})
    info=dict(scope='Offline legacy inference parity only; recorded permitted inputs and declared commands. Not physics or task acceptance.',
        data_source_run=str(data_run),source_snapshot=provenance['source_and_binary_archive'],frames=frames,
        model_joint_names=model.names,sensor_joint_names=names,legacy_source_sha256=sources,
        fixture_sha256=hashlib.sha256(npz.read_bytes()).hexdigest(),
        model_sha256=hashlib.sha256((ROOT/'assets/generated/g1_cad_dynamics.xml').read_bytes()).hexdigest(),
        weights=dict(fast=cfg['policy_sha256'],hiking=baselines['hike'].cfg['actor']['sha256'],encoder=baselines['hike'].cfg['depth_encoder']['sha256']))
    (output/'legacy_v1.json').write_text(json.dumps(info,indent=2));return info


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--data-run',type=Path,required=True);p.add_argument('--snapshot-run',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    r=capture(a.data_run.resolve(),a.snapshot_run.resolve(),a.output.resolve());print(json.dumps({'frames':r['frames'],'fixture_sha256':r['fixture_sha256']}))
