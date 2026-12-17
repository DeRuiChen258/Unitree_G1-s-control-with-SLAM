"""Offline contact-policy calibration from completed physics evidence.

Preserves every original verdict. This is not an acceptance reclassification.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import numpy as np
import mujoco as mj
from evaluation.support_contact import SoleSupportClassifier


def diagnose(run):
    model = mj.MjModel.from_binary_path(str(run/"physics_audit/swept_model.mjb"))
    data = mj.MjData(model)
    names = json.loads((run/"evaluation.torque_schema.json").read_text())["joint_order"]
    labels = json.loads((run/"physics_audit/schema.json").read_text())["geom_labels"]
    lookup = {name: i for i, name in enumerate(labels)}
    joints = []
    for name in names:
        matches = [i for i in range(model.njnt) if (mj.mj_id2name(model, mj.mjtObj.mjOBJ_JOINT, i) or "").endswith("_"+name)]
        if len(matches) != 1: raise ValueError("Saved physical model joint mapping: "+name)
        joints.append(int(model.jnt_qposadr[matches[0]]))
    free = np.flatnonzero(model.jnt_type == int(mj.mjtJoint.mjJNT_FREE))
    if len(free) != 1: raise ValueError("Probe supports a robot-only free base, no unknown dynamic objects")
    root = int(model.jnt_qposadr[free[0]])
    classifier = SoleSupportClassifier(model)
    prior = model.qpos0.copy();counts = Counter();examples = {};old_bad = 0;still_bad = 0
    with (run/"evaluation.jsonl").open() as truth, (run/"physics_audit/contacts.jsonl").open() as contacts:
        for eval_line, contact_line in zip(truth, contacts, strict=True):
            row = json.loads(eval_line);sample = json.loads(contact_line)
            if abs(row["timestamp"]-sample["timestamp"])>1e-9: raise ValueError("Physics evidence clocks")
            # MJWarp computes contacts before integrating the new state. Use
            # the preceding completed-step state to reconstruct those poses.
            data.qpos[:] = prior;mj.mj_kinematics(model, data)
            for contact in sample["contacts"]:
                if contact["allowed"] or (contact["penetration_m"]<=.0005 and np.linalg.norm(contact["force_world_N"])<=1.): continue
                a, b = contact["a"], contact["b"]
                foot_label, world_label = (a, b) if "/Robot/" in a else (b, a)
                if "ankle_roll_link" not in foot_label or "/Robot/" in world_label: continue
                foot, world = lookup[foot_label], lookup[world_label]
                normal = np.array(contact["normal_world"]) * (-1. if foot_label == a else 1.)
                up = data.xmat[model.geom_bodyid[foot]].reshape(3, 3)[:, 2]
                permitted, info = classifier.classify(foot, world, contact["position_world"], normal, data.geom_xpos, data.geom_xmat, up)
                old_bad += 1;still_bad += int(not permitted);counts[info["reason"]] += 1
                examples.setdefault(info["reason"], dict(timestamp=sample["timestamp"], **contact, proposed=info))
            prior[root:root+3] = row["base_position"]
            prior[root+3:root+7] = np.array(row["base_quaternion_xyzw"])[[3, 0, 1, 2]]
            prior[joints] = row["joint_position"]
    return dict(scope="Offline geometric calibration only; original run FAIL remains unchanged", policy_version=classifier.version,
                old_relevant_forbidden_contacts=old_bad, still_forbidden_contacts=still_bad,
                reason_counts=dict(counts), examples=examples)


if __name__ == "__main__":
    p = argparse.ArgumentParser();p.add_argument("run", type=Path);p.add_argument("--output", type=Path, required=True);a = p.parse_args()
    if a.output.exists(): raise FileExistsError(a.output)
    result = diagnose(a.run);a.output.write_text(json.dumps(result, indent=2))
    print(json.dumps({k: v for k, v in result.items() if k != "examples"}, indent=2))
