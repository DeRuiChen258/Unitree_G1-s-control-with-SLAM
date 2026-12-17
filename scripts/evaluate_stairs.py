"""Independent stair traversal evidence; no output is imported by control."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
import yaml

ROOT=Path(__file__).resolve().parents[1]


def floor_descent_supported(contacts,step):
    """Use actual sole-floor contact, never a pitched mid-foot reference."""
    lo,hi=step['x_interval']
    for c in contacts:
        a,b=c['a'],c['b'];robot,world=(a,b) if '/Robot/' in a else (b,a)
        if not c['allowed'] or 'ankle_roll_link' not in robot or '/Arena/Floor' not in world:continue
        if np.linalg.norm(c['force_world_N'])<=5.:continue
        x,_,z=c['position_world']
        if lo<=x<=hi and abs(z-step['top_m'])<.025:return True
    return False


def evaluate(directory):
    p=Path(directory);summary=json.loads((p/'summary.json').read_text())
    layout=json.loads((p/'scene_evaluator_only/layout_evaluator_only.json').read_text())
    physical=json.loads((p/'physics_audit/summary.json').read_text())
    truth=json.loads((p/'evaluation.json').read_text());control=json.loads((p/'control.json').read_text())
    if layout['task']!='task03' or not truth:raise ValueError('A nonempty Task03 physical episode is required')
    cfg=yaml.safe_load((ROOT/'configs/acceptance.yaml').read_text());tol=cfg['physics_thresholds']
    dt=float(np.median(np.diff([r['timestamp'] for r in truth])))
    # Score each actual supporting contact, including brief misses separately.
    supported={};double_platform=0.;max_double=0.;platform_run=0.
    floor_steps=[s for s in layout['stairs'] if s['direction']=='down' and s['top_m']<.01]
    floor_duration={tuple(s['x_interval']):0. for s in floor_steps}
    for line in (p/'physics_audit/contacts.jsonl').open():
        r=json.loads(line);labels=set();platform_feet=set()
        for step in floor_steps:
            if floor_descent_supported(r['contacts'],step):floor_duration[tuple(step['x_interval'])]+=dt
        for c in r['contacts']:
            a,b=c['a'],c['b'];force=np.linalg.norm(c['force_world_N'])
            if force<=5. or not c['allowed']:continue
            robot,world=(a,b) if '/Robot/' in a else (b,a)
            if 'ankle_roll_link' not in robot:continue
            labels.add(world)
            if '/PlatformTop/' in world:platform_feet.add('left' if 'left_' in robot else 'right')
        for label in labels:supported[label]=supported.get(label,0.)+dt
        if len(platform_feet)==2:
            double_platform+=dt;platform_run+=dt;max_double=max(max_double,platform_run)
        else:platform_run=0.
    levels=[]
    for step in layout['stairs']:
        direction=step['direction'];idx=sum(x['direction']==direction for x in levels)
        if direction=='down' and step['top_m']<.01:
            duration=floor_duration[tuple(step['x_interval'])]
        else:
            fragment=f'/stairs_{direction}_{idx}/'
            duration=sum(value for label,value in supported.items() if fragment in label)
        levels.append({**step,'support_duration_s':duration,'visited':duration>=.025})
    last=truth[-1];goal=np.array(layout['goal_marker_position'])[:2]
    distance=float(np.linalg.norm(np.array(last['base_position'])[:2]-goal))
    actual_mpc=np.mean([r.get('mpc_active',False) for r in control])
    wbc_valid=all(r['wbc_status']=='Successful return' and (r['wbc_constraint_violation'] or 0.)<1e-4 for r in control)
    sweep=physical.get('swept_geometry',{})
    checks={
        'audit_geometry_version_valid':physical.get('audit_geometry_version',0)>=2,
        'sole_contact_geometry_policy_valid':physical.get('contact_policy_version',0)>=3,
        'no_runtime_failure':summary['failure'] is None,
        'all_up_levels':all(r['visited'] for r in levels if r['direction']=='up'),
        'all_down_levels':all(r['visited'] for r in levels if r['direction']=='down'),
        'both_feet_supported_on_top':max_double>=.05,
        'independent_goal_reached':distance<.8,
        'controller_declared_complete':bool(summary['controller_declared_complete']),
        'actual_mpc_active':actual_mpc>.9,
        'actual_constrained_wbc':bool(control) and wbc_valid,
        'no_fall':max(r['tilt_rad'] for r in truth)<tol['fall_tilt_rad'],
        'independent_joint_limits':summary.get('evaluation',{}).get('joint_limits',{}).get('pass_limits',False),
        'penetration_within_frozen_limit':physical['maximum_penetration_m']<=tol['penetration_m'],
        'no_unallowed_contact':physical['unallowed_contact_steps']==0,
        'no_contact_capacity_exhaustion':not physical['contact_capacity_hit'],
        'swept_audit_covered':bool(sweep) and sweep['coverage_gap_steps']==0 and sweep['runtime_geometry_pose_validated'],
        'swept_contact_features_classified':sweep.get('contact_policy_version',0)>=3,
        'no_swept_forbidden_overlap':bool(sweep) and sweep['forbidden_intermediate_overlap_steps']==0,
        'swept_penetration_within_frozen_limit':bool(sweep) and sweep['maximum_intermediate_penetration_m']<=tol['penetration_m'],
    }
    checks={k:bool(v) for k,v in checks.items()}
    report={'schema_version':4,'evaluator_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        'final_descent_evidence':'Actual allowed loaded sole-floor contacts in the same frozen interval/height tolerance; no mid-foot height proxy',
        'scope':'Independent development motion/physics evaluation; full acceptance additionally requires five held-out seeds, video decode and privilege/causal audits',
        'run_id':p.name,'seed':summary['seed'],'checks':checks,'motion_physics_pass':all(checks.values()),
        'failed_checks':[k for k,v in checks.items() if not v],'stairs':levels,'goal_distance_m':distance,
        'mpc_active_fraction':float(actual_mpc),'top_double_support_s':double_platform,'maximum_top_double_support_interval_s':max_double,
        'maximum_penetration_m':physical['maximum_penetration_m'],'unallowed_contact_steps':physical['unallowed_contact_steps'],
        'threshold_file':str(ROOT/'configs/acceptance.yaml'),'physics_dt_s':dt}
    (p/'stairs_evaluation_v4.json').write_text(json.dumps(report,indent=2));return report


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('directory',type=Path);args=ap.parse_args()
    print(json.dumps(evaluate(args.directory),indent=2))
