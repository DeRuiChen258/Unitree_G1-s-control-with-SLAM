import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np,json
from pathlib import Path
from matplotlib.font_manager import FontProperties
font=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
trials=json.load(open('results/reports/landing_stance_v54.json'))
fig,ax=plt.subplots(figsize=(10,4.8),layout='constrained')
for t,color in zip([t for t in trials if t['version'] in ['47','50','53','54']],['#808798','#007568','#1b6098','#ac5131']):
    trace=np.array(t['stance_2']['loaded_trace'])
    ax.scatter(trace[:,0],np.linalg.norm(trace[:,1:3],axis=1),s=7,color=color,label='v'+t['version'])
ax.set(xlim=(22.34,23.99),ylim=(-5,165),xlabel='Simulation time (s)',ylabel='Horizontal displacement (mm)')
ax.set_title('G1    /    Left sole after landing on the second descending tread',loc='left',weight='bold',pad=14)
ax.axvline(22.9,color='#686868',ls='--',lw=1)
ax.text(22.91,152,'Third swing starts',color='#555555')
ax.axvline(23.94,color='#686868',ls='--',lw=1)
ax.text(23.92,12,'Third swing ends',ha='right',color='#555555')
ax.grid(axis='y',alpha=.18);ax.spines[['top','right']].set_visible(False);ax.legend(frameon=False,loc='upper left',markerscale=2)
fig.supxlabel('Each point is a flat, loaded sample relative to the initial landing median. Gaps are unscored.',fontsize=10)
fig.savefig('results/figures/wbc_stairs/stance_shift_v54.png',dpi=130)
