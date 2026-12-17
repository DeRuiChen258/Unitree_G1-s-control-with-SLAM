"""Source-course measured XY, height, original time and physical acceptance."""
import json,sys,hashlib
from pathlib import Path
R=Path('results/reports');F=Path('results/figures/wbc_stairs')
versions=sys.argv[1:];out=[]
for v in versions:
    centres=json.load(open(R/f'descent_xy_centres_v{v}.json'))
    run=Path(centres['run']);s=json.load(open(run/'summary.json'))
    evidence=json.load(open(R/(run.name+'_independent_evidence.json')))
    assert evidence['recorded_sources_still_frozen']
    profile=json.load(open(run/'source_case_profile.json'))
    folder=F/(run.name+'_frames')
    video=json.load(open(folder/'video_integrity_and_frames.json'))
    assert video['full_decode_pass'] and int(video['video_stream']['nb_read_frames'])==s['body_video_frames']
    assert hashlib.sha256((run/'body.mp4').read_bytes()).hexdigest()==video['sha256']
    assert all((folder/f).is_file() for f in ['process_frames.png','terminal_frames.png'])
    heights={r['event']:r for r in json.load(open(R/f'height_timing_v{v}.json'))['rows']}
    rows=[]
    for r in centres['descending_records']:
        if r['status']=='EVENT_NOT_EXECUTED':continue
        row=dict(event=r['event'],side=r['side'],status=r['status'],start_s=r['start_s'],end_s=r['end_s'],**{k:a for k,a in heights.get(r['event'],{}).items() if k!='event'})
        for a in 'xy':
            key='actual_sole_world_'+a+'_error_m'
            row[a+'_mm']=round(1000*r[key],2) if key in r else None
        rows.append(row)
    out.append(dict(version=v,run=str(run),duration_s=round(s['simulated_seconds'],3),failure=(s['failure'] or {}).get('message'),
        frames=s['body_video_frames'],video=video['source_mp4'],video_sha256=video['sha256'],process=str((folder/'process_frames.png').resolve()),
        terminal=str((folder/'terminal_frames.png').resolve()),frozen=True,checks=evidence['checks'],strict_pass=evidence['strict_motion_pass'],
        max_pen_mm=round(1000*s['physics']['maximum_penetration_m'],3),forbidden_contact_steps=s['physics']['forbidden_contact_steps'],
        original_config=profile['source_gait_config']['alternating_stairs'],rows=rows))
assert all(d['original_config']==out[0]['original_config'] for d in out)
for d in out:print(d['version'],d['duration_s'],d['max_pen_mm'],d['forbidden_contact_steps'],[(e['x_mm'],e['y_mm']) for e in d['rows']])
(R/f'landing_trials_v{versions[-1]}.json').write_text(json.dumps(out,indent=2)+'\n')
