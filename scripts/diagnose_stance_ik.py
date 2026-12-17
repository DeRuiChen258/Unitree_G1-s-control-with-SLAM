"""Reproduce double-support reachability using recorded proprioception only.

Never imported by the controller. No evaluator trajectory, terrain or episode
layout is read. The saved input and model/library hashes identify the probe.
"""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation
import visual_control as native

ROOT = Path(__file__).resolve().parents[1]


def probe(run, stance):
    row = json.loads((run / "control.json").read_text())[-1]
    model_path = ROOT / "assets/generated/g1_cad_dynamics.xml"
    model = native.RigidModel(str(model_path))
    model.update(np.array(row["estimate_position"]), np.array(row["estimate_quaternion_wxyz"]),
                 np.zeros(3), np.zeros(3), np.array(row["joint_position"]), np.zeros(29))
    state = model.state()
    yaw = Rotation.from_quat(np.array(row["estimate_quaternion_wxyz"])[[1, 2, 3, 0]]).as_euler("xyz")[2]
    plan = json.loads((run / "planning.json").read_text())[-1]
    target_yaw = yaw + np.clip(plan.get("heading_error", 0.), -.12, .12)
    foot_yaw = np.arctan2(state.foot_rotation[stance][1, 0], state.foot_rotation[stance][0, 0])
    difference = np.arctan2(np.sin(target_yaw-foot_yaw), np.cos(target_yaw-foot_yaw))
    pelvis = Rotation.from_euler("z", foot_yaw+.5*difference).as_matrix()
    records = []
    started = time.perf_counter()
    for x in [-.05, -.02, 0., .02]:
        for y in [-.008, 0., .008]:
            for dz in [0., -.02, .02, -.04, .04, -.06, -.08, -.10, -.12, -.14]:
                target = state.feet[stance] + state.foot_rotation[stance] @ np.array([x, y, 0.])
                target[2] = state.com[2] + dz
                answer = model.stance_ik(target, state.feet, state.foot_rotation, pelvis)
                records.append(dict(offset_x=x, offset_y=y, height_change=dz, target_com=target.tolist(),
                    valid=bool(answer.valid), position_error=answer.position_error,
                    rotation_error=answer.rotation_error, margin=answer.minimum_margin,
                    torso_tilt=float(np.arccos(np.clip(answer.torso[2, 2], -1, 1))),
                    pelvis_deviation=float(Rotation.from_matrix(answer.pelvis@pelvis.T).magnitude()),
                    joints=answer.joints.tolist(), iterations=answer.iterations))
    paths = [model_path, Path(native.__file__), run / "control.json", run / "planning.json"]
    return dict(scope="Offline own-model/proprioception reachability; no online constraint or trial outcome changes",
                stance=stance, input_timestamp=row["timestamp"], input=row,
                hashes={str(p.resolve()): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
                wall_seconds=time.perf_counter()-started, valid_count=sum(r["valid"] for r in records), records=records)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("run", type=Path)
    parser.add_argument("--stance", type=int, choices=[0, 1], required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    result = probe(args.run, args.stance)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False))
    print(json.dumps({k: v for k, v in result.items() if k not in ["records", "input", "hashes"]}, indent=2))
    print("Best residual:", sorted(result["records"], key=lambda r: r["position_error"]+r["rotation_error"]*.25)[0])
