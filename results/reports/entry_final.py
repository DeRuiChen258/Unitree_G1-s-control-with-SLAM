"""Post-exit comparison of the calibrated two-step entrance and exact rerun."""
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path.cwd()
REPORTS = ROOT / "results" / "reports"
FIGURES = ROOT / "results" / "figures" / "wbc_stairs"
runs = [
    ("v62 calibration", "entry_pair_source_course_seed702_v62",
     REPORTS / "descent_xy_centres_v62.json",
     REPORTS / "entry_pair_source_course_seed702_v62_independent_evidence.json",
     REPORTS / "entry_repeat_v62.json"),
    ("v65 exact rerun", "entry_pair_repeat_v65",
     REPORTS / "descent_xy_centres_v65.json",
     REPORTS / "entry_pair_repeat_v65_independent_evidence.json",
     REPORTS / "entry_repeat_v65.json"),
]
trials = []
for label, name, centre_path, physics_path, repeat_path in runs:
    run = ROOT / "results" / "runs" / name
    centres = json.loads(centre_path.read_text())
    physical = json.loads(physics_path.read_text())
    repeat = json.loads(repeat_path.read_text())
    summary = physical["summary"]
    video = FIGURES / f"{name}_frames"
    integrity = json.loads((video / "video_integrity_and_frames.json").read_text())
    mp4 = run / "body.mp4"
    assert physical["recorded_sources_still_frozen"]
    assert integrity["full_decode_pass"]
    assert int(integrity["video_stream"]["nb_read_frames"]) == summary["body_video_frames"]
    assert hashlib.sha256(mp4.read_bytes()).hexdigest() == integrity["sha256"]
    assert (video / "process_frames.png").is_file()
    assert (video / "terminal_frames.png").is_file()
    assert repeat["repeated"]
    records = centres["descending_records"][:2]
    errors = [[round(1000 * r[f"actual_sole_world_{axis}_error_m"], 3)
               for axis in "xy"] for r in records]
    trials.append({
        "label": label, "run": str(run.resolve()), "errors_mm": errors,
        "events": [r["event"] for r in records],
        "source_events": repeat["descent_events"],
        "repeated_event_count": len(repeat["repeated"]),
        "duration_s": round(summary["simulated_seconds"], 3),
        "failure": (summary["failure"] or {}).get("message"),
        "source_frozen": physical["recorded_sources_still_frozen"],
        "strict_motion_pass": physical["strict_motion_pass"],
        "physical_checks": physical["checks"],
        "max_penetration_mm": round(1000 * summary["physics"]["maximum_penetration_m"], 3),
        "max_tilt_rad": summary["physics"]["max_tilt_rad"],
        "video": str(mp4.resolve()), "video_sha256": integrity["sha256"],
        "process_png": str((video / "process_frames.png").resolve()),
        "terminal_png": str((video / "terminal_frames.png").resolve()),
        "repeat_report": str(repeat_path.resolve()),
    })
config = json.loads((ROOT / "configs/stair_entry_default.json").read_text())
assert config["entry_only"] and config["second_trim_m"]
assert trials[0]["errors_mm"] == trials[1]["errors_mm"]
assert trials[0]["source_events"] == trials[1]["source_events"]
assert trials[0]["repeated_event_count"] == trials[1]["repeated_event_count"]
report = {
    "scope": "Two-step landing center and exact rerun, plus original repeated descent reference audit.",
    "configuration": str((ROOT / "configs/stair_entry_default.json").resolve()),
    "configuration_values": {
        "crest_x_m": config["terrain_transition_offsets_m"]["CREST_DESCENT"],
        "continued_x_m": config["terrain_transition_offsets_m"]["CONTINUED_DESCENT"],
        "right_y_m": config["lateral_reference_offsets_by_side_m"][1],
        "left_y_m": config["lateral_reference_offsets_by_side_m"][0],
        "second_trim_xy_m": config["second_trim_m"],
    },
    "trials": trials,
    "full_descent_completed": False,
    "strict_physics_accepted": False,
}
(REPORTS / "entry_default_validation.json").write_text(json.dumps(report, indent=2) + "\n")

fig, axes = plt.subplots(1, 2, figsize=(9.2, 4.8), layout="constrained")
colors = ["#7B858F", "#087D77"]
for i, (ax, title) in enumerate(zip(axes, ["First descending tread · right foot",
                                            "Second descending tread · left foot"])):
    ax.axhline(0, color="#647181", lw=0.9, ls="--")
    ax.axvline(0, color="#647181", lw=0.9, ls="--")
    ax.scatter([0], [0], marker="+", s=140, linewidths=2, color="#243142", zorder=4)
    for j, trial in enumerate(trials):
        x, y = trial["errors_mm"][i]
        ax.scatter([x], [y], s=94, color=colors[j], edgecolor="white", linewidth=0.8,
                   zorder=5, label=trial["label"])
        ax.annotate(f"{x:+.2f}, {y:+.2f} mm", (x, y), xytext=(5, 8 + j*10),
                    textcoords="offset points", fontsize=8, color=colors[j])
    ax.set_xlim(-9, 9)
    ax.set_ylim(-9, 9)
    ax.set_aspect("equal")
    ax.set_title(title, fontsize=10, weight="bold")
    ax.set_xlabel("Fore-aft error (mm)")
    ax.set_ylabel("Lateral error (mm)")
    ax.grid(alpha=.14)
axes[1].legend(loc="lower right", frameon=False, fontsize=8)
fig.suptitle("G1 · Measured sole center relative to the tread center", fontsize=13, weight="bold")
fig.supxlabel("Target is the dashed cross. Points are flat, loaded sole-center measurements.", fontsize=9)
fig.savefig(FIGURES / "entry_default_validation.png", dpi=140)
for t in trials:
    print(t["label"], t["errors_mm"], t["duration_s"], t["max_penetration_mm"],
          t["source_frozen"], t["strict_motion_pass"], t["repeated_event_count"])
