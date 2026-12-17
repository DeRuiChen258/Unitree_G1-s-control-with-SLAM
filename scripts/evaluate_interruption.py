"""Distinguish measurement recovery, control response, and actual arrival."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np


def rows(path):
    with path.open() as f:
        yield from map(json.loads, f)


def evaluate(run):
    events = list(rows(run/'head_rgb_interruption.jsonl'))
    start, end = events[0]['start_s'], events[0]['end_s']
    schema = json.loads((run/'head_rgb.schema.json').read_text())
    raw = np.memmap(run/'head_rgb.bin', mode='r', dtype=[
        ('timestamp','<f8'),('sequence','<u8'),('rgb',schema['dtype'],tuple(schema['shape']))])
    expected = raw[(raw['timestamp'] >= start) & (raw['timestamp'] < end)]
    if not len(expected) or len(events) != len(expected):
        raise ValueError('Incomplete injection record')
    for event, frame in zip(events, expected):
        if (event['sequence'] != frame['sequence'] or event['timestamp'] != frame['timestamp']
                or event['raw_sha256'] != hashlib.sha256(frame['rgb'].tobytes()).hexdigest()
                or event['delivered_sha256'] != hashlib.sha256(bytes(frame['rgb'].nbytes)).hexdigest()):
            raise ValueError('Fault injection mismatch')
    trace = json.loads((run/'vision/trace.json').read_text())
    before = [r for r in trace if r['timestamp'] < start and r['valid']]
    affected = [r for r in trace if start <= r['timestamp'] < end]
    after = [r for r in trace if r['timestamp'] >= end and r['valid']]
    control = [(r['timestamp'],r['tracking_valid'],r['mode'],r['gait_completed_steps'],
                r.get('terrain_task',{}).get('phase')) for r in rows(run/'control.jsonl') if r['timestamp']>=start]
    invalid = next((i for i,r in enumerate(control) if not r[1]), None)
    restore = next((i for i,r in enumerate(control) if invalid is not None and i>invalid and r[1] and r[0]>=end), None)
    gap = control[invalid:restore] if invalid is not None else []
    goal = json.loads((run/'development_goal_evaluation_v1.json').read_text())
    prior_map = before[-1]['map_id'] if before else None
    new_map = after[0]['map_id'] if after else None
    return dict(run=run.name, scope='Head RGB only. Raw MP4 and depth unchanged. Recovery of tracking does not prove loop closure.',
                start_s=start,end_s=end,injected=len(events),seen=len(affected),
                all_injected_zero_features=len(affected)==len(events) and all(r['features']==0 for r in affected),
                invalid_during_fault=sum(not r['valid'] for r in affected),
                valid_before=len(before),valid_after=len(after),map_before=prior_map,map_after=new_map,
                same_map=prior_map is not None and prior_map>=0 and new_map==prior_map,
                first_valid_after_end_delay_s=after[0]['timestamp']-end if after else None,
                control_loss_s=gap[0][0] if gap else None,
                control_restore_s=control[restore][0] if restore is not None else None,
                control_modes_during_loss=sorted(set(r[2] for r in gap)),
                phases_during_loss=sorted(set(str(r[4]) for r in gap)),
                steps_completed_during_loss=gap[-1][3]-gap[0][3] if gap else None,
                additional_steps_after_restore=control[-1][3]-control[restore][3] if restore is not None else None,
                tracking_returned=bool(before and after and gap and restore is not None),
                development_arrival_and_physics=goal['development_goal_physics_pass'],
                failed_checks=goal['failed_checks'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    args = parser.parse_args()
    report = evaluate(args.run)
    with (args.run/'interruption_evaluation.json').open('x') as f:
        json.dump(report,f,indent=2,allow_nan=False)
    print(json.dumps(report,indent=2))

