"""Verify real existing recordings. An empty manifest never counts as mission PASS."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--root", type=Path, default=ROOT / "results/videos")
    p.add_argument("--output", type=Path, default=ROOT / "results/videos/video_manifest.json")
    a = p.parse_args()
    entries = []
    for video in sorted(a.root.rglob("*.mp4")):
        meta_path = video.with_suffix(".json")
        metadata = json.loads(meta_path.read_text()) if meta_path.is_file() else {}
        probe = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-count_frames",
            "-show_entries", "stream=codec_name,width,height,r_frame_rate,nb_read_frames,duration",
            "-of", "json", str(video)], capture_output=True, text=True)
        decode = subprocess.run(["ffmpeg", "-v", "error", "-i", str(video), "-f", "null", "-"],
                                capture_output=True, text=True)
        entry = {"path": str(video.resolve()), "bytes": video.stat().st_size,
                 "sha256": hashlib.sha256(video.read_bytes()).hexdigest(),
                 "verified_utc": datetime.now(timezone.utc).isoformat(),
                 "task": metadata.get("task", "sensor_smoke" if metadata.get("scope") == "physics_sensor_smoke_only" else "UNCLASSIFIED"),
                 "seed":metadata.get("seed"),"run_id":metadata.get("run_id"),
                 "source_summary":metadata.get("summary"),"source_config":metadata.get("config"),
                 "recorded_failure":metadata.get("failure"),
                 "metadata": str(meta_path.resolve()), "probe_exit": probe.returncode, "decode_exit": decode.returncode,
                 "probe": json.loads(probe.stdout) if probe.returncode == 0 else probe.stderr,
                 "decode_error": decode.stderr, "mission_evidence": False}
        entries.append(entry)
    report = {"entries": entries, "mission_tasks_01_to_07": "NOT_TESTED",
              "status": "PASS" if entries and all(e["bytes"] > 0 and e["probe_exit"] == e["decode_exit"] == 0 for e in entries) else "FAIL",
              "scope": "File integrity/decodability only, not task success"}
    a.output.parent.mkdir(parents=True, exist_ok=True)
    a.output.write_text(json.dumps(report, indent=2))
    print(json.dumps({k: v for k, v in report.items() if k != "entries"}))
    raise SystemExit(report["status"] != "PASS")


if __name__ == "__main__":
    main()
