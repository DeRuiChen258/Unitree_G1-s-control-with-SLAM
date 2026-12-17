"""Offline comparison of lateral grip and vertical load during handover."""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def plot(run):
    out = run.parents[1] / 'figures' / run.name
    out.mkdir(parents=True, exist_ok=True)
    t, gap, base, wall, _ = np.loadtxt(run/'cup_support.csv', delimiter=',').T
    weight = 9.81 * next(o['mass_kg'] for o in json.loads(
        (run/'scene_evaluator_only/layout_evaluator_only.json').read_text()
    )['objects'] if o['name'] == 'TargetObject')
    vertical = np.zeros((len(t), 2))
    with (run/'physics_audit/contacts.jsonl').open() as stream:
        for i, line in enumerate(stream):
            if t[i] < t[-1]-10:
                continue
            row = json.loads(line)
            if abs(row['timestamp']-t[i]) > 1e-6:
                raise ValueError('Contact clock mismatch')
            for c in row['contacts']:
                a, b = c['a'], c['b']
                if '/TargetObject/' not in a+b:
                    continue
                for side, name in enumerate(('left', 'right')):
                    if f'/{name}_rubber_hand/' in a+b:
                        vertical[i, side] += c['force_world_N'][2] * (1 if '/TargetObject/' in b else -1)
    active = np.flatnonzero(wall > .5)
    start = max(t[-1]-10, t[active[0]]-.3) if active.size else t[-1]-10
    view = t >= start
    fig, axes = plt.subplots(3, 1, figsize=(11, 7), sharex=True, layout='constrained')
    axes[0].plot(t[view], 1000*gap[view], label='Bottom clearance')
    axes[0].axhline(75, color='gray', ls='--', label='Palm entry (75 mm)')
    axes[1].plot(t[view], wall[view], label='Right wall lateral force', color='#994d00')
    for j, label in enumerate(('Left vertical', 'Right vertical')):
        axes[2].plot(t[view], vertical[view,j], label=label)
    axes[2].plot(t[view], base[view], label='Left underside', color='#00865a')
    axes[2].axhline(weight, color='gray', ls='--', label='Cup weight')
    for ax, unit in zip(axes, ('mm', 'N', 'N')):
        ax.set_ylabel(unit)
        ax.legend(loc='upper right', ncol=2)
        ax.grid(alpha=.2)
    axes[2].set_xlabel('Simulation time (s)')
    fig.suptitle(run.name)
    fig.savefig(out/'loads.png', dpi=150)
    plt.close(fig)
    raised = view & (gap >= .05)
    if raised.any():
        print(run.name, 'mean vertical N (left, right), weight N', vertical[raised].mean(0), weight)


if __name__ == '__main__':
    for path in sys.argv[1:]:
        plot(Path(path))
