"""Replay allowed raw sensors/estimated poses to explain a terrain guard hold.

Never opens evaluation.json, scene layout or simulator snapshots.
"""
import argparse
import json
import re
import struct
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import visual_control as control
import visual_navigation as nav

ROOT=Path(__file__).resolve().parents[1]


def frame(run,name,now):
    schema=json.loads((run/(name+'.schema.json')).read_text());size=schema['frame_bytes'];chosen=None
    with (run/(name+'.bin')).open('rb') as f:
        for i in range(schema['frames']):
            f.seek(i*size);ts,sequence=struct.unpack('<dQ',f.read(16))
            if ts<=now:chosen=(i,ts,sequence)
            else:break
        if chosen is None:raise ValueError('No past raw camera frame')
        i,ts,sequence=chosen;f.seek(i*size+16);depth=np.frombuffer(f.read(size-16),np.dtype(schema['dtype'])).reshape(schema['shape']).copy()
    return depth,ts,sequence


def probe(run,now,newton_zero_miss=False):
    run=Path(run);rows=json.loads((run/'control.json').read_text());plans=json.loads((run/'planning.json').read_text())
    row=min(rows,key=lambda r:abs(r['timestamp']-now));now=row['timestamp']
    selectors=[r for r in plans if r.get('component')=='visual_action_selector'];plan=min(selectors,key=lambda r:abs(r['timestamp']-now))
    xy=np.array(plan['terrain_corridor']['position']);views=nav.DepthFreeSpace()
    yaml=(run/'vision/camera.yaml').read_text()
    def kvalue(key):return float(re.search(r'^Camera\.'+key+r':\s*([^\n]+)',yaml,re.M).group(1))
    K=np.array([[kvalue('fx'),0,kvalue('cx')],[0,kvalue('fy'),kvalue('cy')],[0,0,1.]])
    transforms=[];m=control.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'))
    optic=np.array([[0,0,1],[-1,0,0],[0,-1,0.]])
    for camera,name,body,offset,pitch,focal in [(0,'head_depth','torso_link',[.12,0,.30],.35,14.),(1,'terrain_depth','pelvis',[.14,0,.02],1.25,12.)]:
        depth,ts,sequence=frame(run,name,now);r=min(rows,key=lambda r:abs(r['timestamp']-ts))
        m.update(np.array(r['estimate_position']),np.array(r['estimate_quaternion_wxyz']),np.zeros(3),np.zeros(3),np.array(r['joint_position']),np.zeros(29))
        b=m.body_id(body);R=m.rotation(b);T=np.eye(4);T[:3,:3]=R@Rotation.from_euler('y',pitch).as_matrix()@optic;T[:3,3]=m.body_position(b)+R@offset
        intrinsic=K.copy();intrinsic[0,0]*=focal/14.;intrinsic[1,1]*=focal/14.
        views.observe(camera,depth,intrinsic,T,ts,sequence,15. if camera==0 else 6.,(15. if camera==0 else 6.) if newton_zero_miss else 0.)
        transforms.append({'camera':name,'timestamp':ts,'sequence':sequence,'intrinsics':intrinsic.tolist(),'T_odom_optical':T.tolist()})
    cfg=json.loads((ROOT/'configs/hiking_actor.json').read_text())['camera']
    depth,ts,sequence=frame(run,'policy_depth',now);r=min(rows,key=lambda r:abs(r['timestamp']-ts))
    m.update(np.array(r['estimate_position']),np.array(r['estimate_quaternion_wxyz']),np.zeros(3),np.zeros(3),np.array(r['joint_position']),np.zeros(29))
    b=m.torso();R=m.rotation(b);T=np.eye(4);qw,qx,qy,qz=cfg['offset_quaternion_wxyz']
    T[:3,:3]=R@Rotation.from_quat([qx,qy,qz,qw]).as_matrix()@optic;T[:3,3]=m.body_position(b)+R@cfg['offset_position']
    fx=cfg['width']*cfg['focal_length']/cfg['horizontal_aperture'];intrinsic=np.array([[fx,0,(cfg['width']-1)/2],[0,fx,(cfg['height']-1)/2],[0,0,1.]])
    views.observe(2,depth,intrinsic,T,ts,sequence,6.,6. if newton_zero_miss else 0.)
    transforms.append({'camera':'policy_depth','timestamp':ts,'sequence':sequence,'intrinsics':intrinsic.tolist(),'T_odom_optical':T.tolist()})
    points=np.array(row['force_contact_points_world']);forces=np.array(row['force_reference']);active=forces[:,2]>1.
    ground=float(points[active,2].mean()) if active.any() else float(np.min(np.array(row['feet'])[:,2]))
    records=[]
    boxes=m.self_geometry_boxes();top=float(max(box[2]+np.abs(box[3:12].reshape(3,3)[2])@box[12:15] for box in boxes))
    intervals=[(.03,.10),(.10,.25),(.25,.5),(.5,.8),(.8,1.1),(1.1,1.35),(.03,top-ground)]
    intervals+=list(zip(np.arange(.03,top-ground,.03),np.minimum(np.arange(.03,top-ground,.03)+.03,top-ground)))
    for lo,hi in intervals:
        lower=np.r_[xy-.02,ground+lo];upper=np.r_[xy+.02,ground+hi];r=views.box(lower,upper,now)
        records.append({'lower':lower.tolist(),'upper':upper.tolist(),'free':r.free,'occupied':r.occupied,'reason':r.reason,'rays':r.rays,'camera_id':r.camera_id,'source_timestamp':r.source_timestamp})
    return {'scope':'Offline raw-depth/estimated-pose visibility diagnostic only, no simulator/scene/GT reads or control writes','timestamp':now,'map_guard':plan['terrain_corridor'],'own_support_ground':ground,'calibration_source':'Recorded head ORB calibration; terrain focal ratio12/14 from pinned runtime configuration','views':transforms,'records':records,'retrospective_newton_zero_miss':bool(newton_zero_miss)}


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('run',type=Path);p.add_argument('--time',type=float,default=8.);p.add_argument('--output',type=Path);p.add_argument('--newton-zero-miss',action='store_true');a=p.parse_args()
    r=probe(a.run,a.time,a.newton_zero_miss);output=a.output or a.run/'offline_depth_free_space_v1.json'
    if output.exists():raise FileExistsError('Preserve existing probe report: '+str(output))
    output.write_text(json.dumps(r,indent=2));print(json.dumps(r['records'],indent=2))
