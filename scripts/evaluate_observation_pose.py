"""Independent physical and raw-depth evaluation of the goal observation probe."""
import argparse
import json
from pathlib import Path
import numpy as np
import visual_control as control
import visual_navigation as navigation

ROOT=Path(__file__).resolve().parents[1]


class RawDepth:
    def __init__(self,run,name):
        schema=json.loads((run/(name+'.schema.json')).read_text())
        dtype=np.dtype([('timestamp','<f8'),('sequence','<u8'),('depth',np.dtype(schema['dtype']),tuple(schema['shape']))])
        if dtype.itemsize!=schema['frame_bytes']:raise ValueError('Depth recording layout')
        self.records=np.memmap(run/(name+'.bin'),dtype=dtype,mode='r',shape=(schema['frames'],))

    def at(self,timestamp):
        i=int(np.searchsorted(self.records['timestamp'],timestamp+1e-9,side='right')-1)
        if i<0 or abs(float(self.records[i]['timestamp'])-timestamp)>.005:raise ValueError('Depth/view timestamp pairing')
        return self.records[i]['depth']


def evaluate(run,newton_zero_miss=False):
    run=Path(run);rows=json.loads((run/'control.json').read_text());truth=json.loads((run/'evaluation.json').read_text())
    summary=json.loads((run/'summary.json').read_text());physics=json.loads((run/'physics_audit/summary.json').read_text())
    vision=json.loads((run/'vision/trace.json').read_text());active=[r for r in rows if r.get('observation_pose',{}).get('active')]
    if not active:raise ValueError('No actual observation action executed')
    start=active[0];dwell=[r for r in active if r['observation_pose']['state']=='OBSERVE']
    if not dwell:raise ValueError('Observation did not reach its dwell phase')
    completed=next((r for r in rows if r['timestamp']>start['timestamp'] and r['observation_pose']['completed_successfully']),None)
    if completed is None:raise ValueError('Observation did not return successfully')
    peak=dwell[len(dwell)//2];model=control.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'))
    z=np.zeros(3);model.update(np.array(start['estimate_position']),np.array(start['estimate_quaternion_wxyz']),z,z,
        np.array(start['joint_position']),np.zeros(29))
    forward=model.rotation(model.body_id('pelvis'))[:2,0].copy();forward/=np.linalg.norm(forward)
    boxes=model.self_geometry_boxes();head_top=max(b[2]+np.abs(b[3:12].reshape(3,3)[2])@b[12:15] for b in boxes)
    # Predefined diagnostic volume: 0.5m ahead, at the own-CAD head height.
    # Its position is determined before the action, without scene/GT geometry.
    xy=np.array(start['com'][:2])+.5*forward;lower=np.r_[xy-.03,head_top-.03];upper=np.r_[xy+.03,head_top+.02]
    raw=[RawDepth(run,name) for name in ['head_depth','terrain_depth','policy_depth']]

    def query(now,history,maximum_age):
        space=navigation.DepthFreeSpace();past=[v for v in vision if v['timestamp']<=now+1e-9]
        if not history:past=past[-1:]
        for v in past:
            for entry in v['depth_free_space_views']:
                camera=entry['camera_id'];space.observe(camera,raw[camera].at(entry['timestamp']),np.array(entry['intrinsics']),
                    np.array(entry['T_odom_optical']),entry['timestamp'],entry['sequence'],15. if camera==0 else 6., (15. if camera==0 else 6.) if newton_zero_miss else float(entry.get('zero_miss_ray_range_m',0.)))
        r=space.box(lower,upper,now,maximum_age)
        return {'free':r.free,'occupied':r.occupied,'source_timestamp':r.source_timestamp,'camera_id':r.camera_id,'rays':r.rays,'reason':r.reason}

    before=query(max(0.,start['timestamp']-.02),False,.5)
    observed=query(peak['timestamp'],False,.5)
    retained=query(completed['timestamp'],True,2.)
    schema=json.loads((run/'evaluation.torque_schema.json').read_text());waist=schema['joint_order'].index('waist_pitch_joint')
    samples=[r for r in truth if dwell[0]['timestamp']<=r['timestamp']<=dwell[-1]['timestamp']]
    actual=np.array([r['joint_position'][waist] for r in samples]);target=peak['observation_pose']['waist_pitch_reference']
    target=float(target) if target is not None else None
    checks={'no_runtime_failure':summary['failure'] is None,'observation_completed_successfully':completed is not None,
        'independent_joint_limits':summary['evaluation']['joint_limits']['pass_limits'],
        'no_forbidden_contact':physics['unallowed_contact_steps']==0,'penetration_below_4mm':physics['maximum_penetration_m']<=.004,
        'no_forbidden_sweep':physics['swept_geometry']['forbidden_intermediate_overlap_steps']==0,
        'sweep_covered':physics['swept_geometry']['coverage_gap_steps']==0,
        'pose_tilt_below_controller_025rad':max(r['tilt_rad'] for r in truth if active[0]['timestamp']<=r['timestamp']<=active[-1]['timestamp'])<.25,
        'new_head_height_volume_observed':not before['free'] and observed['free'],
        'real_observation_retained_after_neutral':retained['free'],
        'command_sequence_continuous':all(r['sequence']==i+1 for i,r in enumerate(rows))}
    return {'scope':'Single developer reach-and-observe diagnostic; not full Task01/Task03/system acceptance',
        'run_id':run.name,'checks':{k:bool(v) for k,v in checks.items()},'developer_observation_pass':bool(all(checks.values())),
        'observation_interval_s':[active[0]['timestamp'],active[-1]['timestamp']],
        'depth_contract':'newton_planar_zero_miss_v1' if newton_zero_miss else 'recorded_or_generic_planar',
        'retrospective_contract_override':bool(newton_zero_miss),
        'target_waist_pitch_rad':target,'actual_dwell_waist_pitch_mean_rad':float(actual.mean()),
        'actual_dwell_waist_mean_abs_tracking_error_rad':float(np.mean(abs(actual-target))) if target is not None else None,
        'observation_reference_mode':peak['observation_pose'].get('reference_mode','joint_reference'),
        'maximum_penetration_m':physics['maximum_penetration_m'],'head_height_volume':{'lower':lower.tolist(),'upper':upper.tolist()},
        'before':before,'during_observation':observed,'after_neutral_with_bounded_real_history':retained,
        'calibration_source':'Actual per-frame camera K/T/timestamp/sequence recorded by the online perception worker',
        'full_system_acceptance':False}


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('run',type=Path);p.add_argument('--newton-zero-miss',action='store_true',help='Retrospective ideal-renderer diagnostic, never overwrite original report');a=p.parse_args();report=evaluate(a.run,a.newton_zero_miss)
    output=a.run/('observation_evaluation_zero_miss_v2.json' if a.newton_zero_miss else 'observation_evaluation_v1.json')
    if output.exists():raise FileExistsError('Preserve existing observation evaluation')
    output.write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
