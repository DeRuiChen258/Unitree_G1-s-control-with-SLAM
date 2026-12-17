"""Read-only environment and dependency audit. No driver/package changes."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
from datetime import datetime, timezone

ROOT = Path(__file__).resolve().parents[1]
UNITREE = ROOT.parent


def command(argv, timeout=45):
    try:
        p = subprocess.run(argv, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout)
        return {"argv": argv, "exit_code": p.returncode, "output": p.stdout}
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {"argv": argv, "exit_code": 124 if isinstance(exc, subprocess.TimeoutExpired) else 127, "output": str(exc)}


def inventory():
    paths = [UNITREE / p for p in ["Action", "MPC/Low_Level_balance", "WBC/Whole_body_control"]]
    paths += [Path("/home/violet/Workspace/Code/Project/Embodied_AI/Visual/SLAM_ORB"),
              Path("/home/violet/WorkSpace/Code/Project/Embodied_AI/Visual/SLAM_ORB")]
    records = []
    for base in paths:
        files = []
        if base.exists():
            for current, dirs, names in os.walk(base):
                dirs[:] = sorted(d for d in dirs if d not in {".git", "__pycache__", ".venv", ".venv_cuda", "build", ".deps", "Thirdparty", "thirdparty"})
                for name in sorted(names):
                    p = Path(current) / name
                    if p.suffix.lower() in {".py", ".c", ".cpp", ".h", ".hpp", ".cu", ".yaml", ".yml", ".toml", ".md", ".urdf", ".xml", ".usd", ".onnx", ".pt", ".pth", ".so", ".stl", ".obj", ".dae", ".json", ".sh", ".txt"}:
                        entry = {"path": str(p.relative_to(base)), "bytes": p.stat().st_size}
                        # Stream hashes; weights remain read-only and are never loaded as code.
                        h = hashlib.sha256()
                        with p.open("rb") as f:
                            for chunk in iter(lambda: f.read(1024 * 1024), b""):
                                h.update(chunk)
                        entry["sha256"] = h.hexdigest()
                        files.append(entry)
        records.append({"root": str(base), "exists": base.exists(), "files": files,
                        "git": command(["git", "-C", str(base), "rev-parse", "HEAD"]),
                        "dirty": command(["git", "-C", str(base), "status", "--porcelain"])} )
    return records


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=ROOT / "results/audit/environment.json")
    parser.add_argument("--inventory", action="store_true")
    args = parser.parse_args()
    commands = [["uname", "-a"], ["cat", "/etc/os-release"], ["cat", "/proc/driver/nvidia/version"],
                ["nvidia-smi"], ["nvcc", "--version"], ["gcc", "--version"], ["cmake", "--version"],
                ["ninja", "--version"], ["pkg-config", "--modversion", "opencv4", "eigen3"],
                ["ffmpeg", "-version"], ["ffprobe", "-version"], ["df", "-h", str(ROOT)]]
    probe = '''import sys,importlib.metadata as m,ctypes,json
print("python",sys.executable)
for name in ["torch","numpy","opencv-python","isaaclab","isaacsim","newton","mujoco","mujoco-warp","warp-lang","pin","osqp","pybind11","rsl-rl-lib"]:
 try: print(name,m.version(name))
 except m.PackageNotFoundError: print(name,"MISSING")
try:
 print("cuInit",ctypes.CDLL("libcuda.so.1").cuInit(0))
 import torch
 print("cuda_available",torch.cuda.is_available())
 if torch.cuda.is_available():
  print("gpu",torch.cuda.get_device_properties(0))
  a=torch.randn(128,128,device="cuda");b=a@a;torch.cuda.synchronize();print("matmul_finite",bool(torch.isfinite(b).all()))
except Exception as e: print(type(e).__name__,str(e));sys.exit(1)
'''
    commands.append([sys.executable, "-u", "-c", probe])
    lab_python = os.environ.get("VISUAL_LAB_PYTHON")
    if lab_python and Path(lab_python).is_file() and lab_python != sys.executable:
        commands.append([lab_python, "-u", "-c", probe])
    report = {"timestamp_utc": datetime.now(timezone.utc).isoformat(), "conda": os.environ.get("CONDA_DEFAULT_ENV"),
              "commands": [command(c) for c in commands]}
    if args.inventory:
        report["dependencies"] = inventory()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2))
    print(args.output)
    for c in report["commands"]:
        print(c["argv"][:2], c["exit_code"])


if __name__ == "__main__":
    main()
