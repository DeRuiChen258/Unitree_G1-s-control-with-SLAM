"""Offline regression on fixed source-course recordings. Does not certify dynamics."""
import argparse
import hashlib
import json
import math
from pathlib import Path


def require(ok, message):
    if not ok:
        raise ValueError(message)


def check(run, cfg):
    summary = json.loads((run / "summary.json").read_text())
    require(summary["seed"] == cfg["seed"] == 702 and not summary["failure"]
            and summary["controller_declared_complete"] and summary["completed_steps"] == 20,
            "Incomplete or different source course")
    with (run / "planning.jsonl").open() as stream:
        rows = [json.loads(line) for line in stream if "V90_FIXED" in line]
    offsets = [(str(r["descent_ordinal"]), r["fixed_offset_from_v90_xy_m"])
               for r in rows if r["source"] == "V90_FIXED_DISTANCE"]
    require(offsets == list(cfg["offsets_from_v90_m"].items()), "Distance offsets changed")
    tail = [r for r in rows if r["source"] == "V90_FIXED_GROUND_COLLECTION"]
    require(len(tail) == 2, "Missing or repeated floor placement")
    for side, row in enumerate(tail):
        require(row["side"] == side and abs(row["timestamp"] - cfg["floor_queue_s"]) < 1e-6
                and math.dist(row["own_cad_foot_reference"], cfg["floor_references_case_m"][side]) < 1e-6,
                "Unexpected floor position or timing")
    digest = hashlib.sha256()
    consecutive = forbidden = samples = 0
    with (run / "physics.jsonl").open("rb") as stream:
        for samples, line in enumerate(stream, 1):
            digest.update(line)
            r = json.loads(line)
            require(abs(r["timestamp"] - samples * .005) < 1e-6, "Physics sample gap")
            forbidden += int(r["forbidden_contact"])
            # MuJoCo source case only. Ground geom 0, four pads per foot.
            loads = [sum(c["force_world_N"][2] for c in r["contacts"]
                         if c["allowed_sole_support"] and 0 in c["geoms"]
                         and pad <= max(c["geoms"]) < pad + 4) for pad in (66, 81)]
            consecutive = consecutive + 1 if all(f > 20 for f in loads) else 0
    require(abs(samples * .005 - summary["simulated_seconds"]) < 1e-6, "Truncated physics log")
    require(consecutive >= 482, "Terminal double support shorter than v140")
    return dict(sha256=digest.hexdigest(), terminal_samples=consecutive,
                loads_N=loads, forbidden_samples=forbidden)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    paths = parser.parse_args().runs
    require(len(set(p.resolve() for p in paths)) == len(paths) >= 2, "Use distinct recordings")
    config = json.loads((Path(__file__).resolve().parents[1] / "configs/v90_fixed_distances.json").read_text())
    results = [check(p, config) for p in paths]
    require(all(row == results[0] for row in results), "Same-seed physics logs differ")
    print(json.dumps(dict(scope="fixed landing only", runs=len(paths), **results[0])))
