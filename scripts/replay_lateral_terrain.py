"""Raw RGB-D/own-encoder lateral stair-edge probe; no evaluator truth.

Read original synchronized camera samples, filter the owned CAD, and extract
row/column depth silhouettes. No course width, layout or simulator pose is read.
"""
import argparse,json,sys
from pathlib import Path
import numpy as np
import visual_control as control
import visual_native as geometry
import visual_navigation as nav
from visual_runtime.project_paths import original_robot_model
from visual_runtime.terrain_geometry import correct_stair_camera
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from scripts.evaluate_observation_pose import RawDepth


def replay(run):
    profile=json.loads((run/'source_case_profile.json').read_text())
    rows=json.loads((run/'control.json').read_text());times=np.array([r['timestamp'] for r in rows])
    vision=json.loads((run/'vision/trace.json').read_text());plans=json.loads((run/'planning.json').read_text())
    frame=np.array(plans[0]['case_to_odom_rotation']);origin=np.array(plans[0]['case_to_odom_origin'])
    model=control.RigidModel(str(original_robot_model()));raw=[RawDepth(run,s) for s in ['head_depth','terrain_depth']]
    pipelines=[geometry.GpuPipeline(r.records['depth'].shape[2],r.records['depth'].shape[1],geometry.Grid(-1000,-1000,1,1,1)) for r in raw]
    records=[]
    for index,v in enumerate(vision):
        now=v['timestamp']
        if now<17. or index%4:continue
        row=rows[int(np.argmin(abs(times-now)))]
        if abs(row['timestamp']-now)>.00125:raise ValueError('Camera/encoder timestamp mismatch')
        model.update(np.array(row['estimate_position']),np.array(row['estimate_quaternion_wxyz']),np.array(row['estimate_velocity']),np.zeros(3),np.array(row['joint_position']),np.array(row['joint_velocity']))
        boxes=model.self_geometry_boxes();edges=[]
        for view in v['depth_free_space_views']:
            camera=view['camera_id'];K=np.array(view['intrinsics']);T=np.array(view['T_odom_optical'])
            depth=np.ascontiguousarray(raw[camera].at(view['timestamp']),np.float32);h,w=depth.shape
            calibration=geometry.Camera(float(K[0,0]),float(K[1,1]),float(K[0,2]),float(K[1,2]),.08,15. if camera==0 else 6.,False)
            points=pipelines[camera].run(depth,calibration,T.astype(np.float32).reshape(-1).tolist(),True)['points']
            points=nav.filter_self(points,boxes);points,T,_=correct_stair_camera(points,w,h,T,now,camera)
            for axis,organized,ew,eh in [('rows',points,w,h),('columns',np.ascontiguousarray(points.reshape(h,w,3).transpose(1,0,2).reshape(-1,3)),h,w)]:
                found=nav.depth_edges(organized,ew,eh,np.array([0.,1.]))
                for e in found:
                    a,b=(np.array([e[:3],e[3:6]])-origin)@frame;delta=b-a
                    if abs(delta[0])<.12 or abs(delta[1]/delta[0])>.1 or e[7]>.025 or e[8]<16:continue
                    edges.append({'camera_id':camera,'scan_axis':axis,'a_case_m':a.tolist(),'b_case_m':b.tolist(),
                        'height_case_m':float(.5*(a[2]+b[2])),'lower_height_odom_m':float(e[6]),'bracket_m':float(e[7]),'pixels':int(e[8])})
        records.append({'timestamp_s':now,'side_edges':edges})
        print(round(now,3),[(e['camera_id'],e['scan_axis'],round(.5*(e['a_case_m'][1]+e['b_case_m'][1]),4),round(e['height_case_m'],3),round(abs(e['b_case_m'][0]-e['a_case_m'][0]),2)) for e in edges],flush=True)
    return {'scope':__doc__,'run':str(run),'case_rotation':frame.tolist(),'case_origin':origin.tolist(),'records':records,'motion_acceptance':False}

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('run',type=Path);p.add_argument('--output',required=True,type=Path);a=p.parse_args()
    if a.output.exists():p.error('Preserve prior evidence')
    a.output.write_text(json.dumps(replay(a.run.resolve()),indent=2)+'\n')
