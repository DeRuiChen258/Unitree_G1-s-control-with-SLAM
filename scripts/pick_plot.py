"""Plot measured and requested wrist approach outcomes after the run."""
from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

fig,axes=plt.subplots(2,2,figsize=(10,6),sharex=True,sharey='row',layout='constrained')
for col,v in enumerate([164,165]):
    d=Path(f'results/runs/pick_v{v}_702')
    with (d/'control.jsonl').open() as f:
        r=[a for a in map(json.loads,f) if 'pick_phase' in a]
    start=r[0]['timestamp']
    t=np.array([a['timestamp']-start for a in r])
    z=np.array([a['measured_hand_centers'] for a in r])[:,:,2]
    effort=np.array([a['torque'][14] for a in r])
    onset=json.loads((d/'hand_contacts.json').read_text())
    ax,bx=axes[:,col]
    ax.set_title('v'+str(v)+'    /    '+r[-1]['pick_phase'],loc='left')
    ax.plot(t,z[:,0],label='Left palm',color='#246596')
    ax.plot(t,z[:,1],label='Right palm',color='#1d937a',ls='--')
    ax.axhline(r[0]['detected_pick_position'][2],color='#6a6777',ls=':',label='Observed cube')
    bx.plot(t,effort,color='#784998')
    bx.axhline(-25,color='#bb4521',ls='--',label='Lower torque bound')
    bx.set_xlabel('Time from arm start (s)')
    print(v,'peak',abs(effort).max(),'samples at bound',sum(abs(effort)>=24.999),'end',r[-1]['pick_phase'])
    for a in (ax,bx):
        a.spines[['right','top']].set_visible(False)
        if onset:
            first=min(o['first'] for o in onset.values())-start
            a.axvline(first,color='#ca5515',ls=':',label='First hand contact')
        a.grid(alpha=.12)
    ax.legend(fontsize=8)
    bx.legend(fontsize=8)
axes[0,0].set_ylabel('Estimated palm height (m)')
axes[1,0].set_ylabel('Waist pitch command (N m)')
fig.savefig('results/figures/pick_v165_702/arm_tracking.png',dpi=150)
