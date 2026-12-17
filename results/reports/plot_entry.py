from pathlib import Path
import json,sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle
v=sys.argv[1]
r=json.load(open(f'results/reports/descent_xy_centres_v{v}.json'))
fig,axs=plt.subplots(1,2,figsize=(10,4.6),layout='constrained')
for i,(ax,d) in enumerate(zip(axs,r['descending_records'][:2])):
    a,b=[1e3*d['actual_sole_world_'+k+'_error_m'] for k in 'xy']
    ax.axvline(0,color='#516276',lw=1.1,ls='--')
    ax.axhline(0,color='#516276',lw=1.1,ls='--')
    ax.scatter(0,0,color='#263241',marker='+',s=170,lw=2,zorder=3)
    ax.plot([0,a],[0,b],color='#006e77',lw=2.2)
    ax.scatter(a,b,c='#007e81',s=100,zorder=4,edgecolor='white')
    ax.set_xlim(-11,11);ax.set_ylim(-11,11);ax.set_aspect('equal')
    ax.set_ylabel('Lateral error (mm)');ax.set_xlabel('Fore-aft error (mm)')
    ax.grid(alpha=.12)
    ax.set_title(f"Descent {i+1}  /  "+['Right','Left'][i]+f"    ({a:+.2f}, {b:+.2f}) mm",fontsize=11,weight='bold')
fig.suptitle('G1    /    Measured sole centres relative to each original foot lane',weight='bold',fontsize=14)
fig.supxlabel('Cross = target. Dot = median of flat, loaded contact. Positive directions are forward and left.',fontsize=10)
fig.savefig(f'results/figures/wbc_stairs/entry_centres_v{v}.png',dpi=130)
