"""Real physics free-motion acceptance, with simulator-only randomized resets."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import yaml
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.evaluate_free_motion import evaluate


def run(output,seeds,speed=1.1,physics_dt=.0025,control_dt=.005,fusion=False):
    if output.exists():raise FileExistsError("Preserve existing evidence: output must be new")
    output.mkdir(parents=True)
    acceptance=ROOT/"configs/acceptance.yaml";cfg=yaml.safe_load(acceptance.read_text())
    sources=sorted(p for folder in ["src","bindings","include","python","runtime","cuda","scripts","configs","simulation","evaluation"]
                   for p in (ROOT/folder).rglob("*") if p.is_file() and p.suffix in [".py",".cpp",".hpp",".h",".c",".cu",".yaml",".json"])
    manifest={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
    for p in sorted((ROOT/"build").glob("*.so")):manifest[str(p.relative_to(ROOT))]=hashlib.sha256(p.read_bytes()).hexdigest()
    (output/"source_hashes.json").write_text(json.dumps(manifest,indent=2))
    (output/"acceptance_frozen.yaml").write_bytes(acceptance.read_bytes())
    records=[]
    for seed in seeds:
        directory=output/f"seed_{seed}"
        args=[sys.executable,str(ROOT/"scripts/run_closed_loop.py"),"--output",str(directory),"--seconds","7",
              "--seed",str(seed),"--record","--vision","--walk","--physics-audit","--swept-audit","--fast-wbc",
              "--fast-speed",str(speed),"--physics-dt",str(physics_dt),"--control-dt",str(control_dt),"--free-arena","--randomize-start"]
        if fusion:
            args.remove("--fast-wbc")
            args.extend(["--fusion","--hiking-speed",".25","--reference-joint-stops"])
        with (output/f"seed_{seed}.log").open("w") as log:
            code=subprocess.run(args,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT).returncode
        row={"seed":seed,"returncode":code,"directory":str(directory),"pass":False}
        try:
            metrics=evaluate(directory);physics=json.loads((directory/"physics_audit/summary.json").read_text())
            control=json.loads((directory/"control.json").read_text())
            moving=[r for r in control if r["velocity_command_mps"]>.1]
            if fusion:
                active=bool(moving) and all(r["source"]=="VISUAL_ACTION_FUSION" and r["mpc_active"]
                                             and r["mpc_status"]=="Successful return" for r in moving)
            else:
                active=bool(moving) and all(r["source"]=="RL_REFERENCE_CENTROIDAL_MPC_WBC" for r in moving)
            frozen=all((ROOT/name).is_file() and hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==sha for name,sha in manifest.items())
            sweep=physics.get("swept_geometry",{})
            checks={"audit_geometry_version_valid":physics.get("audit_geometry_version",0)>=2,"source_and_binary_frozen":frozen,"swept_coverage":bool(sweep) and sweep["coverage_gap_steps"]==0 and sweep["runtime_geometry_pose_validated"],
                "no_forbidden_swept_overlap":bool(sweep) and sweep["forbidden_intermediate_overlap_steps"]==0,
                "swept_penetration_within_limit":bool(sweep) and sweep["maximum_intermediate_penetration_m"]<=cfg["physics_thresholds"]["penetration_m"],
                "wbc_constraints_satisfied":all(r["wbc_status"]=="Successful return" and (r["wbc_constraint_violation"] or 0.)<=1e-4 for r in control),
                "run_completed":code==0 and metrics["run_failure"] is None,
                "actual_speed_above_1mps":metrics["actual_forward_speed_mps"]>cfg["free_motion"]["minimum_actual_speed_mps"],
                "large_alternating_step":metrics["mean_alternating_step_m"] is not None and metrics["mean_alternating_step_m"]>=.4,
                "no_fall":metrics["max_tilt_rad"]<cfg["physics_thresholds"]["fall_tilt_rad"],
                "no_forbidden_contact":physics["unallowed_contact_steps"]==0,
                "penetration_within_frozen_limit":physics["maximum_penetration_m"]<=cfg["physics_thresholds"]["penetration_m"],
                "contact_buffer_not_exhausted":not physics["contact_capacity_hit"],"actual_mpc_wbc_while_moving":active}
            if fusion:
                from scripts.verify_episode_evidence import verify_archive,verify_sensors,verify_video,digest
                h=json.loads((directory/"launch_provenance.json").read_text())["source_and_binary_sha256"]
                checks["launch_snapshot_frozen"]=all(digest(ROOT/k)==v for k,v in h.items())
                summary=json.loads((directory/"summary.json").read_text())
                checks["joint_limits"]=summary["evaluation"]["joint_limits"]["pass_limits"]
                with (directory/"evaluation.jsonl").open() as samples:
                    end=max(json.loads(line)["timestamp"] for line in samples)
                integrity=dict(archive=verify_archive(ROOT,directory),sensors=verify_sensors(directory),
                               ego=verify_video(directory,end),body=verify_video(directory,end,body=True))
                checks["archive_sensors_and_videos"]=all(v["pass_integrity"] for v in integrity.values())
                (directory/"recording_archive_integrity.json").write_text(json.dumps(integrity,indent=2))
                row['tree']=integrity['archive']['source_tree_sha256']
                checks['same_launch_version']=not records or records[0].get('tree')==row['tree']
            row.update({"pass":all(checks.values()),"checks":checks,"speed_mps":metrics["actual_forward_speed_mps"],
                "mean_step_m":metrics["mean_alternating_step_m"],"max_penetration_m":physics["maximum_penetration_m"],
                "mean_same_foot_stride_m":metrics["mean_same_foot_stride_m"],
                "initial_true_pose":json.loads((directory/"evaluation.json").read_text())[0]["base_position"]})
        except Exception as error:row["evaluation_error"]=str(error)
        records.append(row)
        report={"scope":"Unobstructed large-stride free motion only; not seven-mission acceptance",
                "profile":"fusion_pinned_reference_stops" if fusion else "fast_wbc",
                "seeds":seeds,"requested_speed_mps":speed,"physics_dt_s":physics_dt,"control_dt_s":control_dt,"minimum_independent_seeds":cfg["minimum_seeds"],"records":records,
                "all_seeds_pass":len(records)==len(seeds)>=cfg["minimum_seeds"] and all(r["pass"] for r in records),
                "acceptance_sha256":hashlib.sha256(acceptance.read_bytes()).hexdigest()}
        (output/"summary.json").write_text(json.dumps(report,indent=2));print(json.dumps(row),flush=True)
    return report


if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--output",required=True,type=Path)
    p.add_argument("--fusion",action="store_true",help="Reproduce the fusion v63 profile with pinned reference joint stops and full body recording")
    p.add_argument("--seeds",type=int,nargs="+",default=[601,602,603,604,605])
    p.add_argument("--speed",type=float,default=1.1);p.add_argument("--physics-dt",type=float,default=.0025)
    p.add_argument("--control-dt",type=float,default=.005);a=p.parse_args()
    if len(set(a.seeds))!=len(a.seeds):p.error("Seeds must be distinct")
    result=run(a.output.resolve(),a.seeds,a.speed,a.physics_dt,a.control_dt,a.fusion);sys.exit(0 if result["all_seeds_pass"] else 1)
