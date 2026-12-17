"""Independent event counts for Task05. Force threshold in newtons."""
import json,sys
from pathlib import Path
import numpy as np


def contacts(run):
    pairs={}
    for line in (run/'physics_audit/contacts.jsonl').open():
        if 'rubber_hand' not in line:continue
        row=json.loads(line)
        for c in row['contacts']:
            a,b=c['a'],c['b']
            if 'rubber_hand' in b:a,b=b,a
            if 'rubber_hand' not in a:continue
            force=float(np.linalg.norm(c['force_world_N']))
            if force<=1:continue
            key=a.split('/')[-2]+' on '+b
            entry=pairs.setdefault(key,dict(first=row['timestamp'],peak_N=0.,samples=set()))
            entry['peak_N']=max(entry['peak_N'],force)
            entry['samples'].add(row['timestamp'])
    for value in pairs.values():value['samples']=len(value['samples'])
    print(run.name,pairs)
    (run/'hand_contacts.json').write_text(json.dumps(pairs,indent=2))


if __name__=='__main__':
    for name in sys.argv[1:]:contacts(Path(name))
