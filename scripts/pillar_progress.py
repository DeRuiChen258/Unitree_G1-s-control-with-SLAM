"""Compare actual base traces in the evaluator frame after completion only."""
from pathlib import Path
import argparse
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle


def rows(path):
    with path.open() as stream:
        for line in stream:
            yield json.loads(line)


def render(runs, output):
    traces=[]
    first=None
    fig,(plan,progress)=plt.subplots(2,1,figsize=(10,7),layout='constrained')
    for run in runs:
        metrics=json.loads((run/'pillar_navigation_evaluation.json').read_text())
        scene=json.loads((run/'scene_evaluator_only/layout_evaluator_only.json').read_text())
        objects=[o for o in scene['objects'] if o['name'].startswith('Pillar')]
        goal=scene['goal_marker_position'][:2]
        if first is None:
            first=(objects,goal)
            for obj in objects:
                x,y=obj['center'][:2]
                plan.add_patch(Circle((x,y),obj['radius_m'],color='#626b78'))
                plan.text(x,y,obj['name'][-1],ha='center',va='center',color='white')
            plan.scatter(*goal,c='#006f54',s=130,marker='s',label='Goal')
        elif first!=(objects,goal):
            raise ValueError('Only overlay identical physical layouts')
        trace=np.array([[r['timestamp'],*r['base_position'][:2]] for r in rows(run/'evaluation.jsonl')])
        t,xy=trace[:,0],trace[:,1:]
        distance=np.linalg.norm(xy-np.array(goal),axis=1)
        name=run.name.split('_')[-1]
        line,=plan.plot(*xy.T,lw=1.5,label=name)
        plan.scatter(*xy[-1],s=45,color=line.get_color(),marker='X')
        progress.plot(t,distance,color=line.get_color(),label=name)
        selected=[r for r in rows(run/'planning.jsonl') if r.get('terrain_corridor',{}).get('reason')=='observed_flat_detour']
        first_turn=selected[0]['timestamp'] if selected else None
        if first_turn is not None:
            progress.scatter(first_turn,np.interp(first_turn,t,distance),color=line.get_color(),marker='D')
        traces.append(dict(run=run.name,seed=metrics['seed'],duration_s=t[-1],goal_distance_m=distance[-1],
                           first_detour_s=first_turn,detour_ticks=len(selected),passed=metrics['passed_pillars'],
                           development_pass=metrics['development_pass']))
    plan.set(aspect='equal',xlabel='World X (m)',ylabel='World Y (m)',title='Measured G1 base path   /   X marks final position')
    plan.set_ylim(min(-1.,plan.get_ylim()[0]),max(1.,plan.get_ylim()[1]))
    progress.set(xlabel='Simulation time (s)',ylabel='Distance (m)',title='Distance to visual goal   /   Diamond marks first local detour')
    for a in (plan,progress):
        a.legend(loc='best',ncol=3)
        a.grid(alpha=.18)
    output.mkdir(parents=True,exist_ok=False)
    fig.savefig(output/'progress.png',dpi=145)
    plt.close(fig)
    (output/'metrics.json').write_text(json.dumps(traces,indent=2)+'\n')
    print(traces)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs',type=Path,nargs='+')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    render(args.runs,args.output)
