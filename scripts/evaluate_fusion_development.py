"""Independent developer goal/physics evidence; never imported by an actor."""
import argparse
import json
from pathlib import Path
import sys
import zipfile
import numpy as np
import yaml
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from scripts.verify_episode_evidence import verify_sensors,verify_archive,verify_video


def _load_rows(run, stem):
    jp = run / f"{stem}.json"
    if jp.is_file():
        return json.loads(jp.read_text())
    return [json.loads(line) for line in (run / f"{stem}.jsonl").open()]


def evaluate(run):
    run=Path(run);output=run/'development_goal_evaluation_v1.json'
    if output.exists():raise FileExistsError('Preserve previous evaluation: '+str(output))
    summary=json.loads((run/'summary.json').read_text());truth=_load_rows(run,'evaluation')
    rows=_load_rows(run,'control');physics=json.loads((run/'physics_audit/summary.json').read_text())
    layout=json.loads((run/'scene_evaluator_only/layout_evaluator_only.json').read_text())
    if not rows or not truth or summary['scope']!='visual_action_fusion_centroidal_mpc_wbc_closed_loop':
        raise ValueError('A nonempty actual Fusion physical episode is required')
    end=truth[-1]['timestamp'];window=[x for x in truth if x['timestamp']>=end-.25]
    if len(window)<2 or window[-1]['timestamp']-window[0]['timestamp']<.24:
        raise ValueError('The fixed final250ms speed interval is unavailable')
    speed=float(np.linalg.norm(np.asarray(window[-1]['base_position'])[:2]-np.asarray(window[0]['base_position'])[:2])
                /(window[-1]['timestamp']-window[0]['timestamp']))
    distance=float(np.linalg.norm(np.asarray(truth[-1]['base_position'])[:2]-np.asarray(layout['goal_marker_position'])[:2]))
    integrity={'sensors':verify_sensors(run),'archive':verify_archive(ROOT,run),'video':verify_video(run,end)}
    provenance=json.loads((run/'launch_provenance.json').read_text())
    # Score against the thresholds frozen at launch, never a later local edit.
    with zipfile.ZipFile(ROOT/provenance['source_and_binary_archive']) as archive:
        thresholds=yaml.safe_load(archive.read('configs/acceptance.yaml'))['physics_thresholds']
    sweep=physics['swept_geometry'];active=sum(r.get('mpc_active',False) for r in rows)/len(rows)
    checks={'no_runtime_failure':summary['failure'] is None,'controller_complete':summary['controller_declared_complete'],
        'independent_goal_distance_below_080m':distance<.8,'final_025s_actual_speed_below_008mps':speed<.08,
        'actual_joint_limits':summary['evaluation']['joint_limits']['pass_limits'],
        'no_forbidden_contact':physics['unallowed_contact_steps']==0,
        'penetration_below_frozen_limit':physics['maximum_penetration_m']<=thresholds['penetration_m'],
        'tilt_below_frozen_limit':summary['evaluation']['max_tilt_rad']<thresholds['fall_tilt_rad'],
        'swept_covered':sweep['coverage_gap_steps']==0 and sweep['runtime_geometry_pose_validated'],
        'no_forbidden_sweep':sweep['forbidden_intermediate_overlap_steps']==0,
        'swept_penetration_below_frozen_limit':sweep['maximum_intermediate_penetration_m']<=thresholds['penetration_m'],
        'actual_mpc_active':active>.9,
        'all_constrained_wbc_valid':all(r['wbc_status']=='Successful return' and r['wbc_constraint_violation']<=1e-4 for r in rows),
        'command_sequence_continuous':all(r['sequence']==i+1 for i,r in enumerate(rows)),
        'raw_archive_video_integrity':all(v['pass_integrity'] for v in integrity.values())}
    phases=[]
    for row in rows:
        phase=row.get('terrain_task',{}).get('phase',row.get('selected_reference'))
        if not phases or phase!=phases[-1]['phase']:
            phases.append({'timestamp':row['timestamp'],'phase':phase,'completed_steps':row['gait_completed_steps']})
    report={'scope':'Single developer visual goal approach/stop only; not full SLAM Task01, stairs, grasp or seven-task acceptance',
        'run_id':run.name,'seed':summary['seed'],'checks':checks,'failed_checks':[k for k,v in checks.items() if not v],
        'development_goal_physics_pass':bool(all(checks.values())),'completed_native_steps':summary['completed_steps'],
        'phase_transitions':phases,'simulated_seconds':end,'independent_goal_distance_m':distance,
        'last_025s_actual_speed_mps':speed,'max_tilt_rad':summary['evaluation']['max_tilt_rad'],
        'maximum_penetration_m':physics['maximum_penetration_m'],'mpc_active_fraction':active,
        'source_tree_sha256':integrity['archive']['source_tree_sha256'],'launch_physics_thresholds':thresholds,
        'full_task01_slam_pass':False,'full_system_acceptance':False}
    output.write_text(json.dumps(report,indent=2)+'\n')
    target=run/'recording_archive_integrity.json'
    if not target.exists():target.write_text(json.dumps(integrity,indent=2)+'\n')
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('run',type=Path);args=p.parse_args();r=evaluate(args.run)
    print(json.dumps({k:v for k,v in r.items() if k not in ['phase_transitions','launch_physics_thresholds']},indent=2))
    raise SystemExit(0 if r['development_goal_physics_pass'] else 1)
