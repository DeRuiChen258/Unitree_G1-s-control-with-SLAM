"""Independent closed-run source MuJoCo audit; never imported by an actor."""
import argparse
import json
from pathlib import Path
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from scripts.verify_episode_evidence import verify_sensors,verify_archive,verify_video,digest


def evaluate(run):
    summary=json.loads((run/'summary.json').read_text());schema=json.loads((run/'physics_schema.json').read_text())
    physical=[json.loads(line) for line in (run/'physics.jsonl').open()]
    layout=json.loads((run/'scene_evaluator_only/layout_evaluator_only.json').read_text())
    if not layout.get('source_course'):raise ValueError('Explicit source-course required')
    dt=float(np.median(np.diff([p['timestamp'] for p in physical])));supported={}
    for p in physical:
        surfaces=set()
        for c in p['contacts']:
            if c['loaded'] and c['allowed_sole_support'] and abs(c['force_world_N'][2])>=20.:
                surfaces.update(schema['geometry_names'][i] for i in c['geoms'] if schema['geometry_names'][i] in
                    {'stairs_'+str(i) for i in range(20)})
        for name in surfaces:supported[name]=supported.get(name,0.)+dt
    physics=summary['physics']
    checks={'source_function_completed':summary['controller_declared_complete'],
        'ten_up_surfaces_loaded':all(supported.get('stairs_'+str(i),0.)>=.025 for i in range(10)),
        'nine_down_surfaces_loaded':all(supported.get('stairs_'+str(i),0.)>=.025 for i in range(11,20)),
        'source_joint_limits':physics['joint_limits']['pass_limits'],
        'penetration_4mm':physics['maximum_penetration_m']<=.004,'tilt_0_7rad':physics['max_tilt_rad']<=.7,
        'no_forbidden_contacts':physics['forbidden_contact_steps']==0,'no_external_forces':physics['external_force_peak']==0}
    # Source staircase's last descent is onto floor; completion is required
    # separately rather than treating the final box/root x as that floor step.
    launch=json.loads((run/'launch_provenance.json').read_text())
    changed=[f for f,h in launch['source_and_binary_sha256'].items() if not (ROOT/f).is_file() or digest(ROOT/f)!=h]
    frozen=not changed
    return {'scope':__doc__,'run':str(run),'source_simulator':'MuJoCo original case, not Isaac Lab mission acceptance',
        'summary':summary,'loaded_support_duration_s':supported,'loaded_surfaces':list(supported),
        'support_rule':'Allowed sole contacts >=20N vertical load; each physical step/surface counted once; >=.025s visited',
        'checks':checks,'strict_motion_pass':all(checks.values()),'sensors':verify_sensors(run,False),
        'archive':verify_archive(ROOT,run),'ego_video':verify_video(run,summary['simulated_seconds']),
        'recorded_sources_still_frozen':frozen,'current_files_differ_from_launch':changed,
        'version_comparison_note':'Current files vs launch archive at evaluation time; later development does not establish a during-run mutation',
        'full_system_acceptance':False}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('run',type=Path);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.output.exists():p.error('New report required')
    r=evaluate(a.run.resolve());a.output.write_text(json.dumps(r,indent=2)+'\n')
    print(json.dumps({k:r[k] for k in ['loaded_support_duration_s','checks','strict_motion_pass','recorded_sources_still_frozen']},indent=2))
