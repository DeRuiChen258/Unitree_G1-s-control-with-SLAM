"""Previous sensor records only. Predictions tested against later RGB-D midlines."""
import json,glob,numpy as np,sys
from pathlib import Path
sys.path.insert(0,'scripts')
from calibrate_lateral_landing import calibrate
from visual_runtime.landing_offset import same_foot_lane_bias
results=[]
for v in (45,47):
 d=Path(glob.glob('results/runs/*source_course*v'+str(v))[0])
 plans={p['source_event_index']:p for p in json.load(open(d/'planning.json')) if p.get('accepted') and 'own_cad_foot_reference' in p}
 samples={}
 for r in calibrate(d,Path('configs/stair_terrain_context_offset_v43.json'))['lateral_position_calibration']['records']:
  i=r['source_event_index'];side=r['side'];p=plans[i];centre=p['landing_position_compensation']['lateral_m']
  pred=same_foot_lane_bias(samples,i,side,centre,.085)
  samples[i,side]={s['timestamp_s']:(s['measured_midline_case_y_m'],p['own_cad_foot_reference'][1]-s['foot_case_y_m']) for s in r['samples']}
  if pred:
   actual=float(np.median([a for a,b in samples[i,side].values()]))
   results.append(dict(version=v,event=i,observed_landing_midline_m=actual,original_error_mm=(centre-actual)*1000,prediction_error_mm=(pred['predicted_midline_m']-actual)*1000,prediction=pred))
print(json.dumps(results,indent=2))
