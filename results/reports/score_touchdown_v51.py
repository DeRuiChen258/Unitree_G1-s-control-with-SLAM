"""Offline physical sole height and arrival times. Never part of the actor."""
from pathlib import Path
import json,sys,numpy as np,mujoco as mj
for v in sys.argv[1:]:
    report=json.loads(Path(f'results/reports/descent_xy_centres_v{v}.json').read_text())
    run=Path(report['run']);m=mj.MjModel.from_binary_path(str(run/'model.mjb'));d=mj.MjData(m)
    qi=m.jnt_qposadr[m.actuator_trnid[:,0]]
    physical=[json.loads(l) for l in (run/'physics.jsonl').open()]
    times=np.array([p['timestamp'] for p in physical])
    rows=[]
    for r in report['descending_records']:
        t=r['end_s']
        if times[-1]<t:continue
        p=physical[np.argmin(abs(times-t))]
        foot=m.body(('left','right')[r['side']]+'_ankle_roll_link').id
        d.qpos[:3]=p['root_position_world'];d.qpos[3:7]=p['root_quaternion_wxyz'];d.qpos[qi]=p['joint_position']
        mj.mj_kinematics(m,d)
        sole=d.xpos[foot]+d.xmat[foot].reshape(3,3)@np.array([.035,0,-.035])
        hits=[];pen=[]
        for p in physical:
            if not t-.2<=p['timestamp']<=t+.2:continue
            total=0.
            for c in p['contacts']:
                if foot not in m.geom_bodyid[c['geoms']] or m.geom(r['surface']).id not in c['geoms']:continue
                pen.append(c['penetration_m'])
                if c['allowed_sole_support'] and c['loaded']:total+=abs(c['force_world_N'][2])
            if total>=20:hits.append(p['timestamp'])
        rows.append(dict(event=r['event'],z_at_end_mm=round((sole[2]-r['height_m'])*1000,2),
            initial_loaded_contact_ms=round((min(hits)-t)*1000) if hits else None,
            peak_local_pen_mm=round(max(pen)*1000,2) if pen else None))
    print(v,rows)
    Path(f'results/reports/height_timing_v{v}.json').write_text(json.dumps(dict(scope=__doc__,rows=rows),indent=2)+'\n')
