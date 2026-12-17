"""Offline RGB-D trajectory audit. No simulator state is returned to the actor."""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from evaluate_closed_loop import statistics


def tick(t):
    return round(float(t) * 1_000_000)


def rigid_residual(estimated, actual):
    """Align camera centres once per map with a proper rotation and no scale."""
    x = estimated - estimated.mean(axis=0)
    y = actual - actual.mean(axis=0)
    u, s, vt = np.linalg.svd(x.T @ y)
    if len(x) < 3 or s[1] < 1e-10:
        return None
    rot = u @ np.diag([1., 1., np.linalg.det(u @ vt)]) @ vt
    return np.linalg.norm(x @ rot - y, axis=1)


def base_metrics(rows, truth, vision):
    pairs = [(row, truth[tick(row['timestamp'])]) for row in rows
             if tick(row['timestamp']) in truth and (not vision or row['valid'])]
    if len(pairs) < 2:
        return None, None
    ts = np.array([a['timestamp'] for a, _ in pairs])
    if vision:
        pose = np.array([a['T_odom_base_vision'] for a, _ in pairs])
        pos, ori = pose[:, :3, 3], Rotation.from_matrix(pose[:, :3, :3])
    else:
        pos = np.array([a['estimate_position'] for a, _ in pairs])
        ori = Rotation.from_quat(np.array([a['estimate_quaternion_wxyz'] for a, _ in pairs])[:, [1,2,3,0]])
    xyz = np.array([b['base_position'] for _, b in pairs])
    rot = Rotation.from_quat([b['base_quaternion_xyzw'] for _, b in pairs])
    align = rot[0] * ori[0].inv()
    fitted = align.apply(pos - pos[0]) + xyz[0]
    errors = np.linalg.norm(fitted - xyz, axis=1)
    report = dict(alignment='initial matched base SE3 only', first_s=float(ts[0]), last_s=float(ts[-1]),
                  translation_m=statistics(errors), rotation_rad=statistics((rot.inv()*align*ori).magnitude()),
                  true_net_displacement_m=float(np.linalg.norm(xyz[-1]-xyz[0])))
    return report, (ts, xyz, fitted, errors)


def loss_events(rows):
    events = []
    for row in rows:
        if not row['valid']:
            if not events or events[-1]['next_valid_s'] is not None:
                events.append(dict(start_s=row['timestamp'], invalid_frames=0, next_valid_s=None))
            events[-1]['invalid_frames'] += 1
        elif events and events[-1]['next_valid_s'] is None:
            events[-1]['next_valid_s'] = row['timestamp']
    return events


def read_trajectory(path):
    if not path.exists() or not path.stat().st_size:
        return {}
    rows = np.loadtxt(path, ndmin=2)
    result = {tick(a[0]):a[1:4] for a in rows}
    if rows.shape[1] != 8 or not np.isfinite(rows).all() or len(rows) != len(result):
        raise ValueError(f'Invalid or duplicate trajectory sample in {path}')
    return result


def optimized_export(path, online):
    # ORB can emit repeated predicted poses while tracking is lost. Retain
    # the anomaly in the report, never substitute this file for online poses.
    if not path.exists() or not path.stat().st_size:
        return dict(status='MISSING', rows=0)
    rows = np.loadtxt(path, ndmin=2)
    if rows.shape[1] != 8 or not np.isfinite(rows).all():
        raise ValueError('Invalid optimized trajectory')
    counts = Counter(tick(t) for t in rows[:,0])
    duplicate = {str(t/1e6):n for t,n in counts.items() if n>1}
    unmatched = sum(n for t,n in counts.items() if t not in online)
    return dict(status='ANOMALY' if duplicate or unmatched else 'UNIQUE_MATCHED_TIMES',
                rows=len(rows), duplicate_timestamps_s=duplicate, rows_without_valid_online_pose=unmatched)


def audit(run):
    vision = run/'vision'
    slam = vision/'slam'
    trace = json.loads((vision/'trace.json').read_text())
    with (slam/'online_pose_index.jsonl').open() as f:
        index = [json.loads(s) for s in f]
    online = read_trajectory(slam/'OnlineCameraTrajectory.txt')
    if not index or set(online) != {tick(r['timestamp']) for r in index if r['valid']}:
        raise ValueError('Online pose export and tracking index disagree')
    if [(r['sequence'],tick(r['timestamp'])) for r in trace] != [(r['sequence'],tick(r['timestamp'])) for r in index]:
        raise ValueError('Front end and worker timestamps disagree')
    cameras = json.loads((run/'camera_audit/camera_motion_depth.json').read_text())
    head = {tick(r['timestamp']):r['actual_camera_position'] for r in cameras if r['camera']=='head'}
    if any(tick(r['timestamp']) not in head for r in index):
        raise ValueError('Unmatched head camera sample')
    groups = {}
    for r in index:
        if r['valid']:
            groups.setdefault(r['map_id'], []).append(tick(r['timestamp']))
    reports, series = [], []
    for mid, times in groups.items():
        residual = rigid_residual(np.array([online[t] for t in times]), np.array([head[t] for t in times]))
        reports.append(dict(map_id=mid, frames=len(times), translation_m=statistics(residual) if residual is not None else None))
        if residual is not None:
            series.append((np.array(times)*1e-6, residual))
    with (run/'evaluation.jsonl').open() as f:
        truth = {tick(r['timestamp']):r for r in map(json.loads, f)}
    with (run/'control.jsonl').open() as f:
        fused, path = base_metrics(map(json.loads, f), truth, False)
    measurement, _ = base_metrics(trace, truth, True)
    cells = np.load(vision/'observed_map.npy', allow_pickle=False)
    if cells.ndim != 2 or cells.shape[1] != 7 or not np.isfinite(cells).all():
        raise ValueError('Invalid map')
    report = dict(run=run.name, scope='Offline diagnostic only. No inference of loop closure or relocalization from valid frames.',
                  camera_alignment='rigid least squares on matched head centres per map, no scale. Null for degenerate tracks.',
                  head_samples=len(head), indexed=len(index), orb_valid=len(online), frontend_valid=sum(r['valid'] for r in trace),
                  missing_camera_packets=len(head)-len(index), tracking_state_counts=dict(Counter(r['tracking_state'] for r in index)),
                  worker_loss=loss_events(index), frontend_loss=loss_events(trace),
                  features=statistics([r['features'] for r in trace]),
                  tracked_map_points=statistics([r['tracked_map_points'] for r in trace]),
                  map_changes=sum(r['map_changed'] for r in trace), camera_online=reports,
                  base_vision=measurement, base_fused=fused, local_observed_cells=len(cells),
                  atlas_bytes=(slam/'atlas.osa').stat().st_size,
                  keyframes=len(read_trajectory(slam/'KeyFrameTrajectory.txt')),
                  optimized_export=optimized_export(slam/'CameraTrajectory.txt',online),
                  orb_relocalization_log_count=(slam/'worker.log').read_text(errors='replace').count('Relocalized!!'))
    return report, (path, series, trace, cells)


def plot(dest, report, data):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    path, series, trace, cells = data
    fig, axes = plt.subplots(2, 2, figsize=(12, 7), layout='constrained')
    fig.suptitle(f"{report['run']}    |    RGB-D mapping    •    {report['orb_valid']}/{report['indexed']} tracked", fontsize=16)
    trajectory, errors, features, terrain = axes.flat
    if path is not None:
        t, xyz, aligned, err = path
        trajectory.plot(*xyz[:, :2].T, color='#083d56', label='Physics')
        trajectory.plot(*aligned[:, :2].T, '--', color='#d05b2c', label='Fused estimate')
        trajectory.legend()
        errors.plot(t, err*1000, label='Fused base, initial SE(3)', color='#d05b2c')
    trajectory.set(title='Base trajectory', xlabel='World X (m)', ylabel='World Y (m)', aspect='equal')
    for i,(t,e) in enumerate(series):
        errors.scatter(t,e*1000, s=3, color='#047973', label='ORB camera, rigid fit' if i==0 else None)
    for gap in report['worker_loss']:
        for axis in [features, errors]:
            axis.axvspan(gap['start_s'],gap['next_valid_s'] or trace[-1]['timestamp'], color='#d44b27', alpha=.18)
    errors.set(title='Position residuals', xlabel='Time (s)', ylabel='Error (mm)')
    errors.legend()
    for key, label in [('features','Features'),('tracked_map_points','Tracked map points')]:
        features.plot([r['timestamp'] for r in trace], [r[key] for r in trace], label=label)
    features.legend()
    features.set(title='ORB tracking', xlabel='Time (s)', ylabel='Count')
    surface = terrain.scatter(cells[:,0], cells[:,1], c=cells[:,2], s=1, cmap='viridis')
    terrain.set(aspect='equal', title='Observed local map at stop', xlabel='Odom X (m)', ylabel='Odom Y (m)')
    fig.colorbar(surface, ax=terrain, label='Height (m)')
    fig.savefig(dest, dpi=140)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    report, data = audit(args.run)
    args.output.mkdir(parents=True, exist_ok=False)
    plot(args.output/'mapping.png', report, data)
    (args.output/'metrics.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    print(report['run'], report['orb_valid'], report['camera_online'], report['base_fused'])

