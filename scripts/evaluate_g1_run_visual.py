"""Independent G1_run flat visual-motion score; never full task acceptance."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import zipfile
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import numpy as np
import yaml
from scripts.evaluate_free_motion import evaluate as free_motion
from scripts.verify_episode_evidence import verify_sensors,verify_archive,verify_video,digest


def evaluate(run):
    run=Path(run)
    summary=json.loads((run/'summary.json').read_text())
    physics=json.loads((run/'physics_audit/summary.json').read_text())
    truth=[json.loads(s) for s in (run/'evaluation.jsonl').read_text().splitlines()]
    control=[json.loads(s) for s in (run/'control.jsonl').read_text().splitlines()]
    provenance=json.loads((run/'launch_provenance.json').read_text())
    with zipfile.ZipFile(ROOT/provenance['source_and_binary_archive']) as archive:
        frozen=yaml.safe_load(archive.read('configs/acceptance.yaml'))['physics_thresholds']
        source=json.loads(archive.read('configs/g1_run_source.json'))
    stride=free_motion(run,3.,7.)
    stride['method']='True displacement along initial horizontal heading in preselected [3,7]s. Original independent touchdown detector: measured load >5N, preceding swing >60ms and >30mm clearance, >200ms between same-side touchdowns; intervals >1.5s retained as gaps.'
    (run/'free_motion_metrics.json').write_text(json.dumps(stride,indent=2)+'\n')
    stable=[r for r in truth if r['timestamp']>=1.]
    widths=np.array([r['signed_lateral_ankle_separation_m'] for r in stable])
    control_by_time={round(r['timestamp'],6):r for r in control}
    loaded=[r['signed_lateral_ankle_separation_m'] for r in stable
        if round(r['timestamp'],6) in control_by_time and min(control_by_time[round(r['timestamp'],6)]['foot_load'])>5.]
    integrity={'raw_sensors':verify_sensors(run,False),'source_archive':verify_archive(ROOT,run),
        'ego_video':verify_video(run,truth[-1]['timestamp'])}
    video=run/'body.mp4'
    probe=subprocess.run(['ffprobe','-v','error','-select_streams','v:0','-count_frames','-show_entries',
        'stream=width,height,nb_read_frames,duration','-of','json',str(video)],capture_output=True,text=True,check=True)
    subprocess.run(['ffmpeg','-v','error','-threads','1','-i',str(video),'-f','null','-'],capture_output=True,check=True)
    stream=json.loads(probe.stdout)['streams'][0]
    integrity['body_video']={'pass_integrity':int(stream['nb_read_frames'])>0 and abs(float(stream['duration'])-truth[-1]['timestamp'])<=.05,
        'sha256':digest(video),'stream':stream,'body_visibility':'Separate actual-frame review required'}
    unchanged=all(digest(Path(source['source_root'])/name)==sha for name,sha in source['sha256'].items())
    sweep=physics['swept_geometry']
    checks={'scope_is_g1_run':summary['scope']=='user_g1_run_visual_corridor_original_pd',
        'run_finished':summary['failure'] is None and len(truth)==len(control)==physics['steps'],
        'actual_speed_above_1_mps':stride['speed_greater_than_1_mps'],
        'actual_touchdowns_measured':bool(stride['alternating_step_lengths_m'] and stride['same_foot_strides_m']),
        'legs_do_not_cross':bool(len(widths) and np.min(widths)>0),
        'joint_limits':summary['evaluation']['joint_limits']['pass_limits'],
        'no_fall':summary['evaluation']['max_tilt_rad']<=frozen['fall_tilt_rad'],
        'no_forbidden_contact':physics['unallowed_contact_steps']==0,
        'penetration':physics['maximum_penetration_m']<=frozen['penetration_m'],
        'sampled_sweep':sweep['coverage_gap_steps']==0 and sweep['forbidden_intermediate_overlap_steps']==0,
        'sweep_runtime_geometry_verified':bool(sweep['runtime_geometry_pose_validated']),
        'contact_capacity':not physics['contact_capacity_hit'],
        'real_vision_updates':summary['vision_updates']>0,
        'user_source_unchanged':unchanged,
        'raw_source_video_integrity':all(x['pass_integrity'] for x in integrity.values())}
    result={'scope':'G1_run original policy/PD adapted to a real RGB-D flat-corridor command. Narrow simulation motion check, not official Hiking MoE or full task acceptance.',
        'seed':summary['seed'],'run':str(run.resolve()),'checks':checks,'motion_checks_pass':all(checks.values()),
        'actual_forward_speed_mps':stride['actual_forward_speed_mps'],'fixed_speed_window_s':[3.,7.],
        'mean_alternating_step_m':stride['mean_alternating_step_m'],'mean_same_foot_stride_m':stride['mean_same_foot_stride_m'],
        'touchdown_count':len(stride['touchdown_events']),
        'ankle_separation_after_1s_m':{'minimum':float(np.min(widths)),'median':float(np.median(widths)),
            'maximum':float(np.max(widths)),'loaded_double_support_median':float(np.median(loaded)) if loaded else None},
        'maximum_penetration_m':physics['maximum_penetration_m'],'max_tilt_rad':summary['evaluation']['max_tilt_rad'],
        'launch_thresholds':frozen,'source_tree_sha256':provenance['source_tree_sha256'],
        'user_source_unchanged':unchanged,'integrity':integrity,'whole_body_visibility_acceptance':'PENDING_ACTUAL_FRAME_REVIEW',
        'full_mission_tasks_01_07_pass':False,'reproduction_of_official_moe':False}
    (run/'g1_run_visual_evaluation.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('run',type=Path);a=p.parse_args()
    result=evaluate(a.run)
    print(json.dumps({k:v for k,v in result.items() if k not in ['integrity','launch_thresholds']},indent=2))
    raise SystemExit(0 if result['motion_checks_pass'] else 1)
