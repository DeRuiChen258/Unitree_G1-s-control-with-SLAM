"""Local numerical calibration from completed RGB-D/encoder measurements only."""
import json,sys,numpy as np
from pathlib import Path
sys.path.insert(0,str(Path.cwd()))
from scripts.calibrate_descent_entry import measure
v=sys.argv[1]
reports=[]
for src in sys.argv[2:]:
    path=Path('results/reports/entry_measurement_v'+src+'.json')
    if not path.exists():
        report=measure(Path('results/runs/entry_pair_source_course_seed702_v'+src))
        path.write_text(json.dumps(report,indent=2)+'\n')
    reports.append(json.loads(path.read_text()))
X=np.array([[e['prior_m'] for e in r['records']] for r in reports]).reshape(-1,4)
Y=np.array([[e['residual_m'] for e in r['records']] for r in reports]).reshape(-1,4)
best=np.argmin(np.linalg.norm(Y,axis=1))
if len(X)==2:
    slope=(Y[1]-Y[0])/(X[1]-X[0]+1e-12)
    new=X[best]+Y[best]/np.clip(-slope,.7,3.)
    new=np.where(Y[0]*Y[1]<0,np.clip(new,X.min(0),X.max(0)),new)
else:
    # Joint local linear fit with an identity correction prior.
    dx=X-X[best];dy=Y-Y[best]
    reg=(.002)**2
    J=np.linalg.solve(dx.T@dx+reg*np.eye(4),dx.T@dy-reg*np.eye(4))
    delta=np.linalg.solve(J@J.T+.04*np.eye(4),-J@Y[best])
    new=X[best]+np.clip(delta,-.008,.008)
print('prior, sensor residual (mm)',np.round(np.c_[X,Y]*1000,3))
print('new',new*1000)
cfg=json.load(open('configs/entry_v55.json'))
cfg.update(scope=__doc__,sources=reports,terrain_transition_offsets_m=dict(CREST_DESCENT=new[0],CONTINUED_DESCENT=new[2]),lateral_reference_offsets_by_side_m=[new[3],new[1]])
with open('configs/entry_v'+v+'.json','x') as out:json.dump(cfg,out,indent=2,allow_nan=False)
