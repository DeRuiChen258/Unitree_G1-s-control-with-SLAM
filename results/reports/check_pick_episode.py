"""Development diagnostics only. A run with an incomplete audit must fail closed."""
import json
from pathlib import Path
import sys


def check(run):
    read=lambda name:json.loads((run/name).read_text())
    summary=read("summary.json")
    physics=read("physics_audit/summary.json")
    sweep=read("physics_audit/sweeps.summary.json")
    lift=read("object_lift_v1.json")
    evals=summary["evaluation"]
    steps=evals["samples"]
    with (run/"control.jsonl").open() as f:
        rows=[json.loads(line) for line in f]
    last=rows[-1]
    checks=dict(
        completed=summary["failure"] is None and summary["controller_declared_complete"]
                  and last["behavior_state"]=="TASK_COMPLETE" and last["task_complete"],
        live_observation=last.get("cup_hold_observed",False) and last.get("cup_hold_duration_s",0)>=1.,
        lift=lift["physical_lift_observed"] and lift["longest_continuous_hold_s"]>=1.,
        joints=evals["joint_limits"]["pass_limits"],
        tilt=evals["max_tilt_rad"]<.7,
        complete_records=steps==physics["steps"]==sweep["steps"]==lift["steps"]>0
                         and summary["control_steps"]==len(rows) and not physics["contact_capacity_hit"],
        contacts=physics["unallowed_contact_steps"]==0 and physics["maximum_penetration_m"]<=.004,
        swept=sweep["coverage_gap_steps"]==sweep["forbidden_intermediate_overlap_steps"]==0,
        source=not read("source_freeze.json")["changed"])
    result=dict(run=run.name,checks=checks,development_checks_passed=all(checks.values()),
                mission_acceptance=False,peak_mm=1000*lift["peak_bottom_clearance_m"],
                physical_hold_s=lift["longest_continuous_hold_s"],
                visual_load_hold_s=last.get("cup_hold_duration_s"),last_time=last["timestamp"])
    print(result)
    (run/"episode_check.json").write_text(json.dumps(result,indent=2))


if __name__=="__main__":
    for name in sys.argv[1:]:
        check(Path(name))
