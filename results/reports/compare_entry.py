"""Post-exit comparison of the first two flat, loaded landings. No actor imports."""
import hashlib,json,sys
from pathlib import Path
import numpy as np
R=Path('results/reports');F=Path('results/figures/wbc_stairs')
records=[];prefix=None
for arg in sys.argv[1:]:
    v=int(arg)
    c=json.load(open(R/f'descent_xy_centres_v{v}.json'));d=Path(c['run'])
    p=json.load(open(R/f'{d.name}_independent_evidence.json'))
    s=p['summary'];assert p['recorded_sources_still_frozen']
    frames=F/(d.name+'_frames');meta=json.load(open(frames/'video_integrity_and_frames.json'))
    assert meta['full_decode_pass'] and (frames/'process_frames.png').exists() and (frames/'terminal_frames.png').exists()
    assert meta['sha256']==hashlib.sha256((d/'body.mp4').read_bytes()).hexdigest()
    check=json.load(open(R/f'entry_repeat_v{v}.json'));assert check['repeated']
    goals=json.load(open(d/'planning.json'))
    trim=next((g for g in goals if 'entry_trim_m' in g),None)
    rows=c['descending_records'][:2]
    errors=np.array([[row['actual_sole_world_'+a+'_error_m'] for a in 'xy'] for row in rows])*1000
    h=hashlib.sha256()
    with open(d/'physics.jsonl','rb') as f:
        for line in f:
            if json.loads(line)['timestamp']>rows[0]['end_s']+.15:break
            h.update(line)
    if v==59:prefix=h.hexdigest()
    records.append(dict(version=v,errors_mm=errors.tolist(),distance_mm=np.linalg.norm(errors,axis=1).tolist(),
        prefix_sha256=h.hexdigest(),matches_v59=prefix==h.hexdigest(),second_trim_s=trim['timestamp'] if trim else None,
        repeated_references=len(check['repeated']),duration_s=round(s['simulated_seconds'],3),
        max_pen_mm=s['physics']['maximum_penetration_m']*1000,
        checks=p['checks'],strict_motion_pass=p['strict_motion_pass'],frames=s['body_video_frames'],
        body=str(d/'body.mp4'),process=str((frames/'process_frames.png').resolve()),terminal=str((frames/'terminal_frames.png').resolve())))
    print(v,np.round(errors.flatten(),2),records[-1]['matches_v59'],len(check['repeated']))
(R/'entry_comparison.json').write_text(json.dumps(records,indent=2)+'\n')
