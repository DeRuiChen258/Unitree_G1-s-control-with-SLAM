"""Check the actual history selected by both depth streams around signal loss."""
from pathlib import Path
import json
import sys


def audit(run):
    frames=json.loads((run/'vision/trace.json').read_text())
    events=[json.loads(line) for line in (run/'head_rgb_interruption.jsonl').read_text().splitlines()]
    masked={e['sequence'] for e in events}
    gap=[r for r in frames if r['sequence'] in masked]
    if not gap or len(gap)!=len(masked):
        raise ValueError('Incomplete interruption coverage')
    restored=next(r for r in frames if r['sequence']>max(masked) and r['valid'])
    cleared=all(not r['valid'] and len(r['terrain_memory'])==2 and
                all(m['reset'] and not m['cached'] and m['selected'] is None for m in r['terrain_memory'])
                for r in gap)
    streams=[]
    for i in range(2):
        before=[r for r in frames if r['sequence']<min(masked) and r['terrain_memory'][i]['selected'] is not None]
        after=[r for r in frames if r['sequence']>=restored['sequence'] and r['terrain_memory'][i]['selected'] is not None]
        sources=[r['terrain_memory'][i]['selected'] for r in after]
        streams.append(dict(history_before=len(before),history_after=len(after),
                            oldest_source_after=min(sources,default=None),
                            independent=bool(before and after and min(sources)>=restored['sequence'])))
    return dict(masked_frames=len(gap),cleared=cleared,restore_sequence=restored['sequence'],
                streams=streams,reset_pass=cleared and all(c['independent'] for c in streams))


if __name__=='__main__':
    run=Path(sys.argv[1])
    result=audit(run)
    print(result)
    with (run/'memory_reset_check.json').open('x') as f:
        json.dump(result,f,indent=2)
