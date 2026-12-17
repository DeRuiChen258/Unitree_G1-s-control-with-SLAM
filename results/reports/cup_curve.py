"""Compare post-contact cup motion in simulation time, at the physics sampling rate."""
import json
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

runs=sys.argv[1:]
fig,axes=plt.subplots(3,1,figsize=(10,7),sharex=True,layout="constrained")
for name,color in zip(runs,['#8491a0','#d96523','#2373ac','#05856c','#7c459e'],strict=False):
    d=Path(name)
    a=np.loadtxt(d/'cup_drift.csv',delimiter=',')
    t0=json.load(open(d/'cup_pose_check.json'))['LIFT']['time_s']
    for ax,k in zip(axes,[5,1,4]):
        ax.plot(a[:,0]-t0,a[:,k],lw=1.6,color=color,label=d.name.split('_')[1].upper())
for ax,label in zip(axes,['Base clearance (mm)','Forward drift (mm)','Cup tilt (degrees)']):
    ax.grid(True,color='#e3e8ed',linewidth=.7)
    ax.set_ylabel(label)
    ax.spines[['top','right']].set_visible(False)
    ax.axvline(0,color='#83929a',lw=.8)
axes[0].axhline(50,color='#92272a',ls='--',lw=1,label='50 mm threshold')
axes[0].legend(ncol=5,frameon=False,loc='upper left')
axes[0].set_ylim(top=max(75,axes[0].get_ylim()[1]*1.2))
axes[2].set_xlabel('Seconds from start of grip preload')
axes[0].set_title('G1  /  Open cup, 200 g     •     Task 05, seed 702',loc='left',weight='bold',pad=15)
fig.savefig('results/reports/cup_curve_702.png',dpi=150)
