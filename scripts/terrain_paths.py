"""Plot physical Task04 tracks and measured ankle loads only after simulation exits."""
import json
import math
from pathlib import Path
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
import numpy as np


def plot(ax,run):
    meta=json.loads((run/'scene_evaluator_only/layout_evaluator_only.json').read_text())
    audit=json.loads((run/'terrain_profile_evaluation_v2.json').read_text())
    for obj in meta['objects']:
        x,y,_=obj['center']
        w,h,_=obj['size']
        color='#80c4a0' if obj['name']=='VisualGoalMarker' else '#ced9e8'
        patch=Circle((x,y),obj['radius_m']) if obj.get('shape')=='cylinder' else Rectangle((x-w/2,y-h/2),w,h)
        patch.set(facecolor=color,edgecolor='#7d91ac',lw=.7)
        ax.add_patch(patch)
    with (run/'evaluation.jsonl').open() as f:
        xy=np.array([json.loads(l)['base_position'][:2] for l in f])
    feet={'left':[],'right':[]}
    with (run/'physics_audit/contacts.jsonl').open() as f:
        for l in f:
            for c in json.loads(l)['contacts']:
                if c['allowed'] and math.hypot(*c['force_world_N'])>5:
                    for side in feet:
                        if side+'_ankle_roll_link' in c['a']+c['b']:
                            feet[side].append(c['position_world'][:2])
    for side,color in zip(feet,['#047f78','#e08f26']):
        if feet[side]:
            ax.scatter(*np.array(feet[side]).T,s=1,color=color)
    ax.plot(*xy.T,color='#243a63',lw=1.7)
    ax.scatter(*xy[-1],marker='x',s=48,color='#c63b51',zorder=5)
    ax.axvline(audit['end_x'],ls=':',lw=1,color='#596575')
    ax.set_aspect('equal',adjustable='datalim')
    ax.set_title(f"{meta['terrain_profile'].replace('_',' ').title()}   /   {audit['goal_distance_m']:.2f} m to goal",loc='left',fontsize=11)
    ax.spines[['top','right']].set_visible(False)
    ax.tick_params(labelsize=8)


def main(tag):
    runs=sorted(Path('results/runs').glob('terrain_*_'+tag+'_*'))
    assert len(runs)==7
    fig,axes=plt.subplots(4,2,figsize=(12,11),layout='constrained')
    for ax,run in zip(axes.flat,runs):plot(ax,run)
    ax=axes.flat[-1]
    ax.axis('off')
    for i,(label,color) in enumerate([('Base trajectory (m)','#243a63'),('Left foot contacts >5 N','#047f78'),('Right foot contacts >5 N','#e08f26'),('Final position (x)','#c63b51'),('Green: goal    Dotted: section exit','#596575')]):
        ax.text(.13,.85-i*.16,label,color=color,fontsize=12)
    fig.suptitle('G1   /   Task 04   /   '+tag+'   /   Recorded simulation tracks',fontsize=16)
    fig.savefig(Path('results/figures')/('terrain_'+tag+'_paths.png'),dpi=150)


if __name__=='__main__':
    main(sys.argv[1])
