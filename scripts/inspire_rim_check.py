"""Replay saved head RGB-D and export the checked diameter-to-posture table."""
import json
from pathlib import Path
import numpy as np
from visual_runtime.cup import cup_from_depth
from visual_runtime.inspire_wrap import solve

root=Path(__file__).resolve().parents[1]
rows=[]
for n in range(38,43):
    path=root/'results/runs'/f'ftp_g1_{n}'
    prior=np.r_[np.load(path/'plant.npz')['xy'],.57]
    for frame in sorted(path.glob('ego_*.npz')):
        with np.load(frame) as data:
            center,diameter=cup_from_depth(**data,detected=prior,with_diameter=True)
        rows.append(dict(frame=str(frame.relative_to(root)),center=center.tolist(),diameter_m=diameter))
assert len(rows)==15
(root/'results/reports/inspire_rims.json').write_text(json.dumps(rows,indent=2))
poses={i:solve(i/1000) for i in range(60,101)}
(root/'configs/inspire_wrap_table.json').write_text(json.dumps(poses,indent=2))
