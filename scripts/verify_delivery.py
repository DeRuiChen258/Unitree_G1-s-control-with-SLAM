"""Verify the concrete partial delivery and record actual command exits."""
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for data in iter(lambda: f.read(1024 * 1024), b""):
            h.update(data)
    return h.hexdigest()


def main():
    commands = [
        (["bash", "scripts/build.sh"], "logs/reproduction_build.log"),
        ([sys.executable, "scripts/audit_privilege.py"], "logs/reproduction_privilege.log"),
        ([sys.executable, "scripts/audit_videos.py"], "logs/reproduction_videos.log"),
        ([sys.executable, "scripts/trace_requirements.py"], "logs/reproduction_traceability.log"),
    ]
    records = []
    for argv, log in commands:
        start = time.perf_counter()
        with (ROOT / log).open("w") as f:
            proc = subprocess.run(argv, cwd=ROOT, stdout=f, stderr=subprocess.STDOUT)
        records.append({"argv": argv, "cwd": str(ROOT), "exit_code": proc.returncode, "log": log,
                        "wall_seconds": time.perf_counter() - start})
    baseline = json.loads((ROOT / "results/audit/environment_full_inventory.json").read_text())
    changed = [];checked = 0
    for dependency in baseline["dependencies"]:
        for item in dependency["files"]:
            path = Path(dependency["root"]) / item["path"]
            checked += 1
            if not path.is_file() or sha(path) != item["sha256"]:
                changed.append(str(path))
    external = {"checked_files": checked, "changed_or_missing": changed,
                "status": "PASS" if not changed else "FAIL", "scope": "Only enumerated dependency files"}
    (ROOT / "results/audit/external_integrity.json").write_text(json.dumps(external, indent=2))
    required = ["README.md", "TASK.md", "ARCHITECTURE.md", "CHANGELOG.md", "configs/acceptance.yaml",
                "requirements_traceability.md", "requirements_traceability.json", "docs/source_audit.md",
                "docs/acceptance_status.md", "results/reports/acceptance_report.md",
                "results/reports/physics_audit.md", "results/reports/privilege_audit.md",
                "results/reports/performance_report.md", "results/videos/video_manifest.json",
                "results/videos/smoke/g1_rgbd_imu.mp4", "results/videos/smoke/g1_rgbd_imu.npz",
                "results/maps/actual_ego_frame/report.json", "results/trajectories/tum_vo_initial/frames.json",
                "results/profiling/perception_initial.json"]
    missing = [p for p in required if not (ROOT / p).is_file() or (ROOT / p).stat().st_size == 0]
    trace = json.loads((ROOT / "requirements_traceability.json").read_text())
    evidence_missing = sorted({e for row in trace["requirements"] for e in row["evidence"] if not (ROOT / e).exists()})
    report = {"utc": datetime.now(timezone.utc).isoformat(), "commands": records,
              "external": external, "missing_files": missing, "missing_evidence_paths": evidence_missing,
              "requirements_rows": len(trace["requirements"]), "project_complete": False,
              "scope": "Partial native/sensor delivery verification, not seven-task acceptance"}
    ok = not (changed or missing or evidence_missing or any(x["exit_code"] for x in records))
    report["status"] = "PASS" if ok else "FAIL"
    (ROOT / "results/reports/delivery_verification.json").write_text(json.dumps(report, ensure_ascii=False, indent=2))
    manifest = []
    for path in sorted(ROOT.rglob("*")):
        if not path.is_file() or path.is_symlink() or any(p.startswith("build") or p == "__pycache__" for p in path.relative_to(ROOT).parts):
            continue
        if path.name == "artifact_manifest.json":
            continue
        manifest.append({"path": str(path.relative_to(ROOT)), "bytes": path.stat().st_size, "sha256": sha(path)})
    (ROOT / "results/reports/artifact_manifest.json").write_text(json.dumps(manifest, indent=2))
    print(json.dumps({"status": report["status"], "commands": len(records), "external_checked": checked,
                      "external_changed": len(changed), "missing": missing, "evidence_missing": evidence_missing,
                      "project_complete": False}, ensure_ascii=False))
    raise SystemExit(not ok)


if __name__ == "__main__":
    main()
