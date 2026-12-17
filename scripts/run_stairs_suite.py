"""Frozen, held-out, real IsaacLab stair episodes; failures are always retained."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import yaml

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from simulation.provenance import capture
from scripts.evaluate_stairs import evaluate
from scripts.verify_episode_evidence import digest,verify_sensors,verify_archive,verify_video


def run(output,seeds,physics_dt=.001,control_dt=.001,seed_role='heldout'):
    if output.exists():raise FileExistsError(output)
    output.mkdir(parents=True);acceptance=ROOT/'configs/acceptance.yaml'
    cfg=yaml.safe_load(acceptance.read_text());(output/'acceptance_frozen.yaml').write_bytes(acceptance.read_bytes())
    capture(ROOT,output/'suite_provenance.json');frozen=json.loads((output/'suite_provenance.json').read_text())
    records=[]
    for seed in seeds:
        directory=output/f'seed_{seed}'
        args=[sys.executable,str(ROOT/'scripts/run_closed_loop.py'),'--output',str(directory),'--seconds','24',
              '--seed',str(seed),'--vision','--walk','--mission','task03','--hiking-wbc','--hiking-speed','.25',
              '--physics-dt',str(physics_dt),'--control-dt',str(control_dt),'--reference-joint-stops','--record','--swept-audit']
        with (output/f'seed_{seed}.log').open('x') as f:code=subprocess.run(args,cwd=ROOT,stdout=f,stderr=subprocess.STDOUT).returncode
        row=dict(seed=seed,returncode=code,directory=str(directory),motion_physics_evidence_pass=False)
        try:
            summary=json.loads((directory/'summary.json').read_text());metrics=evaluate(directory)
            sensors=verify_sensors(directory);archive=verify_archive(ROOT,directory)
            seconds=summary['evaluation']['samples']*physics_dt;video=verify_video(directory,seconds)
            immutable=all((ROOT/name).is_file() and digest(ROOT/name)==sha for name,sha in frozen['source_and_binary_sha256'].items())
            same_tree=archive['source_tree_sha256']==frozen['source_tree_sha256']
            checks=dict(motion_physics=metrics['motion_physics_pass'],raw_sensor_integrity=sensors['pass_integrity'],
                        source_archive_integrity=archive['pass_integrity'],video_integrity=video['pass_integrity'],
                        sources_binaries_frozen=immutable and same_tree,normal_completion=code==0 and summary['failure'] is None)
            row.update(checks=checks,motion_physics_evidence_pass=all(checks.values()),
                       failed_checks=metrics['failed_checks'],maximum_penetration_m=metrics['maximum_penetration_m'],
                       goal_distance_m=metrics['goal_distance_m'],stair_visits=metrics['stairs'])
            (directory/'recording_archive_integrity.json').write_text(json.dumps(dict(sensors=sensors,archive=archive,video=video),indent=2))
        except Exception as error:row['evaluation_error']=str(error)
        # A failed episode's continuous original is indexed exactly like a success.
        if (directory/'ego.mp4').is_file():
            target=ROOT/'results/videos/task03'/output.name/f'seed_{seed}';target.mkdir(parents=True,exist_ok=True)
            try:os.link(directory/'ego.mp4',target/'episode.mp4')
            except OSError:shutil.copy2(directory/'ego.mp4',target/'episode.mp4')
            if (directory/'ego.json').is_file():shutil.copy2(directory/'ego.json',target/'episode.json')
        records.append(row)
        report=dict(scope='Task03 motion/physics/raw-source-video evidence; full system acceptance still requires privilege/causal audits and all seven tasks',
                    seed_role=seed_role,physics_dt_s=physics_dt,control_dt_s=control_dt,
                    seeds=seeds,minimum_seeds=cfg['minimum_seeds'],records=records,
                    all_motion_physics_evidence_pass=len(records)==len(seeds)>=cfg['minimum_seeds'] and all(r['motion_physics_evidence_pass'] for r in records),
                    full_system_acceptance=False,source_tree_sha256=frozen['source_tree_sha256'])
        (output/'summary.json').write_text(json.dumps(report,indent=2));print(json.dumps(row),flush=True)
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--seeds',type=int,nargs='+',default=[801,802,803,804,805])
    p.add_argument('--physics-dt',type=float,default=.001);p.add_argument('--control-dt',type=float,default=.001)
    p.add_argument('--seed-role',choices=['development','heldout'],default='heldout');a=p.parse_args()
    if len(set(a.seeds))!=len(a.seeds):p.error('Distinct held-out seeds required')
    result=run(a.output.resolve(),a.seeds,a.physics_dt,a.control_dt,a.seed_role);raise SystemExit(0 if result['all_motion_physics_evidence_pass'] else 1)
