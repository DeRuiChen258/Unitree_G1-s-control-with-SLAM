"""Plot only physically measured flat, loaded sole centres."""
import json,sys
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
v=sys.argv[1]
data=json.loads(Path('results/reports/landing_trials_v'+v+'.json').read_text())
fig,axes=plt.subplots(2,1,figsize=(11,6.4),layout='constrained')
colors=['#717787','#167570','#b27e24','#b45948','#5996b9','#4d4289','#337957']
for ax,axis,label in zip(axes,['x_mm','y_mm'],['Fore-aft error  (mm)','Lateral error  (mm)']):
    for i,trial in enumerate(data):
        for j,row in enumerate(trial['rows']):
            if row[axis] is None:continue
            x=j+1+(i-(len(data)-1)/2)*.11;y=row[axis]
            ax.bar(x,y,width=.098,color=colors[i],label='v'+trial['version'] if j==0 else None)
            ax.text(x,y+(1 if y>=0 else -1),f'{y:+.1f}',ha='center',va='bottom' if y>=0 else 'top',fontsize=8)
    ax.set_ylabel(label)
    ax.set_xticks([1,2,3],['Descent 1 / R','Descent 2 / L','Descent 3 / R'])
    ax.spines[['right','top','left']].set_visible(False)
    ax.axhline(0,color='#34394a',lw=.8);ax.grid(axis='y',alpha=.16);ax.set_axisbelow(True);ax.margins(y=.23)
axes[0].legend(ncols=len(data),loc='lower left',frameon=False,fontsize=9)
fig.suptitle('G1   /   Measured landing errors at flat, loaded contact     •     MuJoCo seed 702',fontsize=14)
fig.supxlabel('Blank = no qualifying landing. Positive X is forward. Positive Y is left of the original foot lane.',fontsize=10)
fig.savefig('results/figures/wbc_stairs/landing_trials_v'+v+'.png',dpi=145)
