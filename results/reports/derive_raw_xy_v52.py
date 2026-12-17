"""Use the uncorrected sensor baseline, avoiding feedback of earlier command biases."""
import json,hashlib,statistics
from pathlib import Path
base=json.load(open('configs/stair_xy_landing_offset_v46.json'))
raw=json.load(open('configs/stair_landing_offset_v35.json'))
run=Path('results/runs')/Path(raw['source_run']).name
for f,h in raw['source_record_sha256'].items():
    assert hashlib.sha256((run/f).read_bytes()).hexdigest()==h
plans={p['source_event_index']:p for p in json.load(open(run/'planning.json')) if p.get('accepted') and 'own_cad_foot_reference' in p}
def height(i):return plans[i]['observed_tread']['observed_height_case_m']
rows=raw['records']
for r in rows:
    i=r['source_event_index']
    assert height(i)<height(i-1)-.08
    r['offset_context']='CONTINUED_DESCENT' if height(i-1)<height(i-2)-.08 else 'CREST_DESCENT'
    assert abs(statistics.median(s['centre_minus_foot_x_m'] for s in r['observations'])-r['offset_m'])<1e-8
assert {r['side'] for r in rows if r['offset_context']=='CONTINUED_DESCENT'}=={0,1}
offsets={key:statistics.median(r['offset_m'] for r in rows if r['offset_context']==key) for key in base['terrain_transition_offsets_m']}
base.update(scope=__doc__,source_run=str(run.resolve()),source_record_sha256=raw['source_record_sha256'],records=rows,terrain_transition_offsets_m=offsets,forward_offset_m=statistics.median(offsets.values()))
for k in ['paired_camera_encoder_frames','unpaired_frames']:base.pop(k,None)
with open('configs/stair_raw_xy_v52.json','x') as out:json.dump(base,out,indent=2)
print(offsets)
