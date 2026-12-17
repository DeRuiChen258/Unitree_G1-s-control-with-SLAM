"""Native processing of an actual saved egocentric sensor frame; no scene access."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
import visual_native as native


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--capture", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    a = p.parse_args()
    if a.output.exists():
        p.error("choose a new output directory")
    a.output.mkdir(parents=True)
    with np.load(a.capture, allow_pickle=False) as data:
        rgb = np.ascontiguousarray(data["rgb"])
        depth = np.ascontiguousarray(data["depth"][:, :, 0])
        k = data["intrinsic"]
    c = native.Camera(float(k[0, 0]), float(k[1, 1]), float(k[0, 2]), float(k[1, 2]), .1, 15., False)
    # Known authored extrinsic only: torso (+X forward,+Y left,+Z up)
    # from ROS optical (+X right,+Y down,+Z forward). Not a world-pose query.
    transform = np.array([[0, 0, 1, .12], [-1, 0, 0, 0], [0, -1, 0, .30], [0, 0, 0, 1]], np.float32)
    t = transform.reshape(-1).tolist()
    g = native.Grid(-2, -3, .1, 100, 60)
    cpu = native.pipeline_cpu(depth, c, g, t)
    if not native.cuda_compiled:
        raise RuntimeError("CUDA evidence requires compiled custom kernels")
    gpu = native.GpuPipeline(depth.shape[1], depth.shape[0], g).run(depth, c, t)
    np.testing.assert_allclose(cpu["points"], gpu["points"], equal_nan=True, atol=3e-6, rtol=2e-6)
    np.testing.assert_array_equal(cpu["count"], gpu["count"])
    np.savez_compressed(a.output / "geometry.npz", **{key: value for key, value in gpu.items() if key != "kernel_ms"})
    tracker = native.RgbdVo(float(k[0, 0]), float(k[1, 1]), float(k[0, 2]), float(k[1, 2]))
    vo = tracker.track(rgb, depth, 0.)
    vo.pop("T_odom_camera")
    report = {"scope": "Actual Isaac Lab sensor frame to native C++/CUDA geometry",
              "capture": str(a.capture), "sha256": hashlib.sha256(a.capture.read_bytes()).hexdigest(),
              "cpu_gpu_points_and_cell_count": "PASS",
              "finite_points": int(np.isfinite(gpu["points"]).all(axis=1).sum()),
              "grid_observed_cells": int(np.count_nonzero(gpu["count"])), "frame": "torso_link",
              "T_torso_optical": transform.tolist(), "vo": vo,
              "limitations": ["Torso-frame statistics are not a gravity-aligned navigation map",
                              "A single image cannot validate temporal VO, SLAM, localization or motion",
                              "No autonomous planner/control loop; no world truth used"]}
    (a.output / "report.json").write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
