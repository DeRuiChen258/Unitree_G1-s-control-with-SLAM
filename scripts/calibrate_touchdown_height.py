"""Calibrate the command height residual from camera edges and sole FK only."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from visual_runtime.terrain_geometry import DepthEdge


def vertical_gap(edges,foot,reference,ts):
    """Height of own sole above the observed upper edge at the foot's lane."""
    matches=[]
    for e in edges:
        if abs(e.timestamp_s-ts)>1e-5 or e.position_bracket_m>.025:continue
        a,b=np.array([e.endpoint_a_m,e.endpoint_b_m])
        if abs(b[1]-a[1])<1e-5 or not min(a[1],b[1])<=foot[1]<=max(a[1],b[1]):continue
        q=a+(b-a)*(foot[1]-a[1])/(b[1]-a[1])
        if .07<=q[0]-foot[0]<=.3 and abs(q[2]-reference[2])<=.04:
            matches.append((e.position_bracket_m,float(foot[2]-q[2])))
    if not matches or np.ptp([v for _,v in matches])>.01:return None
    return min(matches)[1]


def calibrate(run):
    files=['control.json','planning.json','vision/trace.json']
    control,plans,frames=[json.loads((run/f).read_text()) for f in files]
    epoch=next(c['terrain_task']['single_epoch_s'] for c in control if 'single_epoch_s' in c['terrain_task'])
    events={p['source_event_index']:p for p in plans if p.get('accepted') and 'own_cad_foot_reference' in p}
    times=np.array([c['timestamp'] for c in control]);rows=[]
    for i,p in sorted(events.items()):
        if not (p.get('observed_tread') or {}).get('source_descending_transition'):continue
        if not np.allclose(p['case_to_odom_rotation'],np.eye(3)):raise ValueError('Calibration requires aligned axes')
        side=p['side'];end=epoch+p['source_event_end_s'];samples=[]
        for f in frames:
            ts=f['timestamp']
            if abs(ts-end)>.081:continue
            c=control[int(np.argmin(abs(times-ts)))]
            if abs(c['timestamp']-ts)>.00125:continue
            gap=vertical_gap(map(DepthEdge.from_record,f['terrain_depth_edges']),c['feet'][side],c['foot_reference'][side],ts)
            if gap is not None:samples.append((ts,gap))
        before=[s for s in samples if s[0]<=end];after=[s for s in samples if s[0]>end]
        if not before or not after:continue
        lo,hi=max(before),min(after)
        if hi[0]-lo[0]>.081:continue
        gap=float(np.interp(end,[lo[0],hi[0]],[lo[1],hi[1]]))
        rows.append(dict(event=i,side=side,end_s=end,bracket=[lo,hi],estimated_end_gap_m=gap))
    if len(rows)<3 or {r['side'] for r in rows}!={0,1}:raise ValueError('Need measured landings from both feet')
    offset=-float(np.median([r['estimated_end_gap_m'] for r in rows]))
    if not -.035<=offset<=0.:raise ValueError('Outside supported touchdown bias')
    return dict(scope=__doc__,run=str(run.resolve()),samples=rows,vertical_offset_m=offset,
        sha256={f:hashlib.sha256((run/f).read_bytes()).hexdigest() for f in files})


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('run',type=Path);p.add_argument('--base',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():p.error('New calibration file required')
    cfg=json.loads(a.base.read_text());report=calibrate(a.run)
    cfg.update(vertical_offset_m=report['vertical_offset_m'],touchdown_calibration=report)
    a.output.write_text(json.dumps(cfg,indent=2)+'\n');print(json.dumps(report,indent=2))
