"""Replay estimator samples against FTP wrist references without simulator state."""
import json
import zipfile
import hashlib
import sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from visual_runtime.controller import native
from visual_runtime.ftp_pick import OUTPUT,FtpPick,load_table


def tracking(run):
    model=native.RigidModel(str(OUTPUT))
    launch=json.loads((run/'launch_provenance.json').read_text())
    key='python/visual_runtime/ftp_pick.py'
    archive=Path(__file__).resolve().parents[1]/launch['source_and_binary_archive']
    with zipfile.ZipFile(archive) as z:
        source=z.read(key)
    assert hashlib.sha256(source).hexdigest()==launch['source_and_binary_sha256'][key]
    old=b'[[60],[30]]' in source and b'wrist_trim' not in source
    pick=None
    rows=[]
    with (run/'control.jsonl').open() as stream:
        for line in stream:
            item=json.loads(line)
            if 'ftp_diameter_m' not in item:
                continue
            now=item['timestamp']
            model.update(np.array(item['estimate_position']),np.array(item['estimate_quaternion_wxyz']),
                         np.zeros(3),np.zeros(3),np.array(item['joint_position']),np.zeros(29))
            if pick is None:
                pick=FtpPick(model,item['detected_pick_position'],now,item['ftp_diameter_m'],load_table())
                if old:
                    pick.turn=R.from_euler('z',np.arctan2(pick.yaw[1],pick.yaw[0])+np.deg2rad([[60],[30]]))
            if item['pick_phase'] not in ('ALIGN','CLOSE'):
                break
            ref=pick.update(model,now)
            if old:
                t=now-pick.start
                def ramp(s):
                    u=np.clip(s,0,1)
                    return u*u*(3-2*u)
                ref[1]-=pick.wrist_trim
                ref[1,2]-=(pick.wall[2]-.006)*ramp(t/3.2)
                ref[1,2]-=.06*ramp(t/3.2)*(1-ramp((t-2.3)/1.4))
                ref[0,2]-=.145*ramp(t/3.2)
            if 'wrist_reference' in item:
                ref=np.array(item['wrist_reference'])
            points,_=pick.frame_targets(ref)
            delta=pick.centers(model)-ref
            angles=[]
            for i,body in enumerate(pick.ids):
                basis=(points[6*i:6*i+3]-ref[i]).T/.16
                angles.append(float(np.rad2deg(R.from_matrix(basis@model.rotation(body).T).magnitude())))
            rows.append(dict(t=now,phase=item['pick_phase'],error_mm=(delta*1000).tolist(),
                             error_deg=angles,forward_z=float(model.rotation(pick.ids[1])[2,0]),
                             arm_rad=item['joint_position'][22:]))
    (run/'ftp_tracking.json').write_text(json.dumps(rows))
    if rows:
        for r in rows[::400]+[rows[-1]]:
            print(r['t'],r['phase'],np.round(r['error_mm'][1],1),round(r['error_deg'][1],1),round(r['forward_z'],2))
    else:
        print('No FTP tracking samples')


if __name__=='__main__':
    tracking(Path(sys.argv[1]))
