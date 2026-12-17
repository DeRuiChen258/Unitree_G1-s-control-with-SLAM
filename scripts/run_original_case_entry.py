#!/usr/bin/env python3
"""Run the calibrated two-tread visual entrance and original repeated WBC descent."""
from pathlib import Path
import runpy
import sys

ROOT = Path(__file__).resolve().parents[1]
RUNNER = ROOT / "scripts" / "run_original_case_visual.py"
CALIBRATION = ROOT / "configs" / "stair_entry_default.json"

sys.argv = [
    str(RUNNER),
    *sys.argv[1:],
    "--source-course",
    "--entry-only",
    "--landing-calibration",
    str(CALIBRATION),
]
runpy.run_path(str(RUNNER), run_name="__main__")
