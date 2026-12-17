"""Task02 development evaluator: actual cylinders, arrival and physical integrity."""
import argparse
import json
from pathlib import Path
import sys
import zipfile
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import numpy as np
import yaml
from scripts.verify_episode_evidence import verify_sensors,verify_archive,verify_video


def evaluate(run):
    run=Path(run)
    summary=json.loads((run/'summary.json').read_text())
    physics=json.loads((run/'physics_audit/summary.json').read_text())
    truth=[json.loads(s) for s in (run/'evaluation.jsonl').read_text().splitlines()]
    layout=json.loads((run/'scene_evaluator_only/layout_evaluator_only.json').read_text())
    provenance=json.loads((run/'launch_provenance.json').read_text())
    with zipfile.ZipFile(ROOT/provenance['source_and_binary_archive']) as archive:
        criteria=json.loads(archive.read('configs/task02_acceptance.json'))
        thresholds=yaml.safe_load(archive.read('configs/acceptance.yaml'))['physics_thresholds']
    goal=np.array(layout['goal_marker_position'])[:2]
    final=np.array(truth[-1]['base_position'])[:2]
    distance=float(np.linalg.norm(final-goal))
    start=np.array(truth[0]['base_position'])[:2];heading=goal-start;heading/=np.linalg.norm(heading)
    pillars=[o for o in layout['objects'] if o['name'].startswith('Pillar')]
    passed=sum(int((final-np.array(o['center'])[:2])@heading>o['radius_m']) for o in pillars)
    times=np.array([r['timestamp'] for r in truth]);xy=np.array([r['base_position'][:2] for r in truth])
    i=int(np.argmin(abs(times-(times[-1]-criteria['final_mean_speed_window_s']))))
    final_speed=float(np.linalg.norm(xy[-1]-xy[i])/(times[-1]-times[i]))
    lateral=np.array([-heading[1],heading[0]])
    integrity={'sensors':verify_sensors(run,False),'source_archive':verify_archive(ROOT,run),'ego_video':verify_video(run,times[-1])}
    integrity['body_video']=verify_video(run,times[-1],body=True)
    sweep=physics['swept_geometry']
    checks={'correct_task':summary['mission']=='task02','finished_without_error':summary['failure'] is None,
        'controller_arrived':summary['controller_declared_complete'],
        'all_three_real_cylinders':len(pillars)==3 and all(o.get('shape')=='cylinder' for o in pillars),
        'goal_reached':distance<=criteria['goal_marker_horizontal_distance_m'],
        'all_pillars_passed':passed>=criteria['minimum_passed_pillars'],
        'stopped_at_goal':final_speed<=criteria['final_mean_speed_limit_mps'],
        'joint_limits':summary['evaluation']['joint_limits']['pass_limits'],
        'no_fall':summary['evaluation']['max_tilt_rad']<=thresholds['fall_tilt_rad'],
        'no_forbidden_contact':physics['unallowed_contact_steps']==0,
        'penetration':physics['maximum_penetration_m']<=thresholds['penetration_m'],
        'sampled_sweep':sweep['coverage_gap_steps']==0 and sweep['forbidden_intermediate_overlap_steps']==0,
        'sweep_geometry':bool(sweep['runtime_geometry_pose_validated']),
        'capacity':not physics['contact_capacity_hit'],
        'source_raw_video_integrity':all(i['pass_integrity'] for i in integrity.values())}
    report={'scope':'Independent pillar navigation development; online full 3D planning, multi-seed mission release and integrated MPC/WBC remain separate.',
        'checks':checks,'development_pass':all(checks.values()),'seed':summary['seed'],'duration_s':float(times[-1]),
        'goal_distance_m':distance,'passed_pillars':passed,'final_mean_speed_mps':final_speed,
        'maximum_lateral_route_excursion_m':float(np.max(np.abs((xy-start)@lateral))),
        'maximum_penetration_m':physics['maximum_penetration_m'],'forbidden_contact_steps':physics['unallowed_contact_steps'],
        'launch_criteria':criteria,'launch_physics_thresholds':thresholds,'integrity':integrity,
        'full_task02_acceptance':False,'full_tasks_01_07_acceptance':False,'body_video_visibility':'Separate original frame review required'}
    (run/'pillar_navigation_evaluation.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('run',type=Path);a=p.parse_args();r=evaluate(a.run)
    print(json.dumps({k:v for k,v in r.items() if k not in ['integrity','launch_criteria','launch_physics_thresholds']},indent=2))
    raise SystemExit(0 if r['development_pass'] else 1)
