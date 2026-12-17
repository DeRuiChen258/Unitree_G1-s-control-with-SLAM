"""Fine calibration after the first measured landing, using RGB-D/sole residuals only."""
import json,sys
import numpy as np
from pathlib import Path
sys.path.insert(0,str(Path.cwd()))
from scripts.calibrate_descent_entry import measure
versions=sys.argv[2:]
data=[]
for v in versions:
    d=Path('results/runs/entry_pair_source_course_seed702_v'+v)
    path=Path('results/reports/entry_measurement_v'+v+'.json')
    if not path.exists():path.write_text(json.dumps(measure(d),indent=2)+'\n')
    r=json.loads(path.read_text())
    profile=json.loads((d/'source_case_profile.json').read_text())['landing_position_calibration']
    r['trim']=profile.get('second_trim_m',[0.,0.])
    data.append(r)
X=np.array([d['trim'] for d in data]);Y=np.array([d['records'][1]['residual_m'] for d in data])
i=np.argmin(np.linalg.norm(Y,axis=1));dx=X-X[i];dy=Y-Y[i]
reg=.002**2
J=np.linalg.solve(dx.T@dx+reg*np.eye(2),dx.T@dy-reg*np.eye(2))
delta=np.linalg.solve(J@J.T+.02*np.eye(2),-J@Y[i])
new=X[i]+delta
print(np.round(np.c_[X,Y]*1000,3),new*1000)
cfg=json.load(open('configs/entry_v'+versions[0]+'.json'))
cfg.update(second_trim_m=new.tolist(),second_calibration=data)
with open('configs/entry_v'+sys.argv[1]+'.json','x') as out:json.dump(cfg,out,indent=2,allow_nan=False)
