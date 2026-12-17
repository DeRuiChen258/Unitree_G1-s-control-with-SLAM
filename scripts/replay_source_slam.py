"""Replay byte-exact recorded RGB-D into real ORB for offline crash diagnosis.

No physics state, evaluator, planner or controller is read or run.
"""
import argparse
import faulthandler
import json
import os
import time
from pathlib import Path
import numpy as np


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path);parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--recorded-wall-timing',action='store_true')
    parser.add_argument('--ipc',action='store_true',help='Exercise the actual isolated runtime worker and shutdown protocol')
    args=parser.parse_args();run=args.run.resolve();out=args.output.resolve()
    if out.exists():parser.error('New evidence directory required')
    out.mkdir(parents=True);faulthandler.enable();os.chdir(out)
    from visual_runtime.slam_process import VOCAB,OrbProcess
    streams=[]
    for name in ['head_rgb','head_depth']:
        schema=json.loads((run/(name+'.schema.json')).read_text())
        dtype=np.dtype([('timestamp','<f8'),('sequence','<u8'),('pixels',schema['dtype'],tuple(schema['shape']))])
        if dtype.itemsize!=schema['frame_bytes']:raise ValueError('Recording layout')
        stream=np.memmap(run/(name+'.bin'),dtype=dtype,mode='r')
        if len(stream)!=schema['frames']:raise ValueError('Recording frame count')
        streams.append(stream)
    rgb,depth=streams
    if len(rgb)!=len(depth) or not np.array_equal(rgb['timestamp'],depth['timestamp']):raise ValueError('Unpaired RGB-D')
    timing=json.loads((run/'vision/trace.json').read_text()) if args.recorded_wall_timing else None
    if timing is not None and len(timing)!=len(rgb):raise ValueError('Recorded processing schedule is incomplete')
    if args.ipc:slam=OrbProcess(run/'vision/camera.yaml',out/'slam')
    else:
        import visual_slam
        slam=visual_slam.OrbSlam(str(VOCAB),str(run/'vision/camera.yaml'))
    valid=0;started=time.monotonic()
    with (out/'tracking.jsonl').open('x') as log:
        for index,(image,measurement) in enumerate(zip(rgb,depth)):
            if timing is not None:
                deadline=started+(timing[index]['wall_result_ready_ns']-timing[0]['wall_result_ready_ns'])/1e9
                delay=deadline-time.monotonic()
                if delay>0:time.sleep(delay)
            result=slam.track(np.ascontiguousarray(image['pixels']),np.ascontiguousarray(measurement['pixels']),float(image['timestamp']))
            valid+=int(result['valid'])
            log.write(json.dumps({'timestamp':float(image['timestamp']),'valid':result['valid'],
                'tracking_state':result['tracking_state'],'features':result['features']})+'\n')
    if args.ipc:
        slam.close();status=json.loads((out/'slam/trajectory_export.json').read_text())
    else:status=slam.save(str(out/'CameraTrajectory.txt'),str(out/'KeyFrameTrajectory.txt'))
    report={'scope':'Offline recorded RGB-D SLAM regression, not online motion or Task01 acceptance',
        'source_run':str(run),'frames':len(rgb),'valid_frames':valid,'recorded_wall_timing':args.recorded_wall_timing,
        'runtime_ipc_worker':args.ipc,'export':status}
    (out/'summary.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report),flush=True)


if __name__=='__main__':main()
