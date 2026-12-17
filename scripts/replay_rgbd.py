"""Real RGB-D file replay through native ORB/PnP VO. No GT file is read."""
import argparse
import csv
import json
from pathlib import Path
import time
import cv2
import numpy as np
import visual_native as native


def index(path):
    result = []
    for line in path.read_text().splitlines():
        if not line.strip() or line.startswith("#"):
            continue
        t, file = line.split()[:2]
        result.append((float(t), file))
    return result


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--dataset", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--frames", type=int, default=80)
    p.add_argument("--fx", type=float, required=True);p.add_argument("--fy", type=float, required=True)
    p.add_argument("--cx", type=float, required=True);p.add_argument("--cy", type=float, required=True)
    p.add_argument("--depth-scale", type=float, required=True)
    a = p.parse_args()
    if a.frames < 2 or not np.isfinite(a.depth_scale) or a.depth_scale <= 0:
        p.error("positive depth scale and at least two frames required")
    if a.output.exists():
        p.error("output exists; choose a new run directory to preserve failures")
    a.output.mkdir(parents=True)
    rgb_entries, depth_entries = index(a.dataset / "rgb.txt"), index(a.dataset / "depth.txt")
    depth_times = np.array([x[0] for x in depth_entries])
    tracker = native.RgbdVo(a.fx, a.fy, a.cx, a.cy)
    rows = [];used_depth = set()
    for ts, rgb_file in rgb_entries:
        i = int(np.argmin(np.abs(depth_times - ts)))
        if abs(depth_times[i] - ts) > .02 or i in used_depth:
            continue
        used_depth.add(i)
        rgb = cv2.imread(str(a.dataset / rgb_file), cv2.IMREAD_COLOR)
        depth = cv2.imread(str(a.dataset / depth_entries[i][1]), cv2.IMREAD_UNCHANGED)
        if rgb is None or depth is None:
            raise RuntimeError("Unreadable actual RGB-D source")
        rgb = cv2.cvtColor(rgb, cv2.COLOR_BGR2RGB)
        depth = depth.astype(np.float32) / a.depth_scale
        before = time.perf_counter()
        result = tracker.track(rgb, depth, ts)
        pose = result.pop("T_odom_camera")
        result["native_wall_ms"] = (time.perf_counter() - before) * 1000
        result["rgb_file"] = rgb_file;result["depth_file"] = depth_entries[i][1]
        result["T_odom_camera"] = pose.tolist()
        rows.append(result)
        if len(rows) >= a.frames:
            break
    (a.output / "frames.json").write_text(json.dumps(rows, indent=2))
    tracked = sum(r["valid"] for r in rows)
    (a.output / "summary.json").write_text(json.dumps({
        "algorithm": "OpenCV ORB + RGB-D PnP RANSAC VO; NOT full SLAM",
        "dataset": str(a.dataset), "frames": len(rows), "tracked_frames": tracked,
        "scope": "offline dataset validation, NOT Isaac Lab/G1 mission evidence",
        "ground_truth_read": False, "calibration": vars(a) | {"dataset": str(a.dataset), "output": str(a.output)},
    }, indent=2))
    print(f"frames={len(rows)} tracked={tracked} output={a.output}")
    if tracked == 0:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
