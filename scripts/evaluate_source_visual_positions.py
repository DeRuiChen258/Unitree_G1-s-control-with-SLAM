"""Post-exit visual-position audit. Never import this in an online component.

Ground truth is used ONLY to score recorded camera-map target positions.
This does not label a correct visual position as a successful physical step.
"""
import argparse
import json
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.verify_episode_evidence import verify_sensors,verify_archive,verify_video,digest
from scripts.evaluate_stairs import evaluate as evaluate_stairs


def lines(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def evaluate(run):
    run=Path(run).resolve()
    summary=json.loads((run/'summary.json').read_text())
    controls=lines(run/'control.jsonl');truth=lines(run/'evaluation.jsonl')
    decisions=lines(run/'planning.jsonl')
    layout=json.loads((run/'scene_evaluator_only/layout_evaluator_only.json').read_text())
    times=np.array([row['timestamp'] for row in truth]);records=[]
    for decision in decisions:
        if not decision.get('accepted') or 'own_cad_foot_reference' not in decision:continue
        row=min(controls,key=lambda r:abs(r['timestamp']-decision['timestamp']))
        actual=truth[int(np.argmin(abs(times-row['timestamp'])))]
        delta=abs(actual['timestamp']-row['timestamp'])
        if delta>float(summary['performance']['simulated_seconds']/len(truth))+1e-8:
            raise ValueError('Visual position/evaluator timestamp pairing exceeds one physics step')
        estimated_rotation=Rotation.from_quat(np.asarray(row['estimate_quaternion_wxyz'])[[1,2,3,0]]).as_matrix()
        actual_rotation=Rotation.from_quat(actual['base_quaternion_xyzw']).as_matrix()
        R=actual_rotation@estimated_rotation.T
        t=np.asarray(actual['base_position'])-R@row['estimate_position']
        target=np.asarray(decision['own_cad_foot_reference']);ground=np.asarray(decision['observed_ground'])
        case=(target-decision['case_to_odom_origin'])@np.asarray(decision['case_to_odom_rotation'])
        target_world=R@target+t;ground_world=R@ground+t
        tread=next((s for s in layout['stairs'] if s['x_interval'][0]<=target_world[0]<=s['x_interval'][1]),None)
        records.append({'timestamp':decision['timestamp'],'pairing_delta_s':delta,'side':decision['side'],
            'case_goal_m':case.tolist(),'world_goal_evaluator_only_m':target_world.tolist(),
            'observed_ground_world_evaluator_only_m':ground_world.tolist(),
            'source_lane_error_m':float(case[1]-(.085 if decision['side']==0 else -.085)),
            'original_startup_x_error_m':float(case[0]-[.28,.50][len(records)]) if len(records)<2 else None,
            'tread_centre_x_error_m':float(target_world[0]-np.mean(tread['x_interval'])) if tread else None,
            'observed_surface_height_error_m':float(ground_world[2]-tread['top_m']) if tread else None,
            'observed_tread':decision.get('observed_tread')})
    seconds=summary['performance']['simulated_seconds']
    integrity={'sensors':verify_sensors(run,False),'source_archive':verify_archive(ROOT,run),
        'ego_video':verify_video(run,seconds)}
    source=json.loads((run/'launch_provenance.json').read_text())
    immutable=all((ROOT/name).is_file() and digest(ROOT/name)==sha for name,sha in source['source_and_binary_sha256'].items())
    physics=json.loads((run/'physics_audit/summary.json').read_text())
    stairs=evaluate_stairs(run)
    centres=[abs(r['tread_centre_x_error_m']) for r in records if r['tread_centre_x_error_m'] is not None]
    heights=[abs(r['observed_surface_height_error_m']) for r in records if r['observed_surface_height_error_m'] is not None]
    report={'scope':'Post-exit actual camera-map goal positions; correctness is separate from completed physical steps',
        'run_id':run.name,'seed':summary['seed'],'records':records,
        'maximum_observed_tread_centre_x_error_m':max(centres,default=None),
        'maximum_observed_tread_height_error_m':max(heights,default=None),
        'scope_limit':'Only accepted recorded targets, not unseen ten-level map accuracy',
        'source_tree_sha256':source['source_tree_sha256'],'recorded_sources_still_frozen':immutable,
        'recording_archive_integrity':integrity,'simulated_seconds':seconds,
        'runtime_failure':summary['failure'],'completed_steps':summary['completed_steps'],
        'joint_limits':summary['evaluation']['joint_limits'],'maximum_tilt_rad':summary['evaluation']['max_tilt_rad'],
        'maximum_penetration_m':physics['maximum_penetration_m'],
        'unallowed_contact_steps':physics['unallowed_contact_steps'],
        'up_levels_visited':sum(s['visited'] for s in stairs['stairs'] if s['direction']=='up'),
        'down_levels_visited':sum(s['visited'] for s in stairs['stairs'] if s['direction']=='down'),
        'stair_motion_physics_pass':stairs['motion_physics_pass'],'full_system_acceptance':False}
    output=run/'visual_position_evaluation_v1.json'
    if output.exists():raise FileExistsError(output)
    output.write_text(json.dumps(report,indent=2)+'\n')
    return report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs',type=Path,nargs='+');parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if args.output.exists():parser.error('Preserve previous audit; select a new output')
    reports=[evaluate(run) for run in args.runs]
    report={'scope':'Development visual-position evidence, not held-out stair motion acceptance',
        'records':reports,'same_recorded_source_tree':len({r['source_tree_sha256'] for r in reports})==1,
        'all_recorded_sources_still_frozen':all(r['recorded_sources_still_frozen'] for r in reports),
        'motion_successes':sum(r['stair_motion_physics_pass'] for r in reports),'full_system_acceptance':False}
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({'seeds':[r['seed'] for r in reports],'same_recorded_source_tree':report['same_recorded_source_tree'],
        'all_recorded_sources_still_frozen':report['all_recorded_sources_still_frozen'],
        'motion_successes':report['motion_successes'],
        'maximum_centre_error_m':[r['maximum_observed_tread_centre_x_error_m'] for r in reports],
        'maximum_height_error_m':[r['maximum_observed_tread_height_error_m'] for r in reports]},indent=2))


if __name__=='__main__':main()
