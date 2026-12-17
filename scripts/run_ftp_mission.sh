#!/usr/bin/env bash
# Task 05 developer run. Preserve the simulator exit code after evidence export.
set -eo pipefail
cd "$(dirname "$0")/.."
source scripts/env.sh
name=${1:?supply a fresh run name}
seed=${2:-702}
[[ "$name" =~ ^[A-Za-z0-9_-]+$ && "$seed" =~ ^[0-9]+$ ]] || exit 2
out=results/runs/$name
[[ ! -e "$out" && ! -e logs/$name.log ]] || { echo 'Existing run name' >&2; exit 2; }
status=0
"$VISUAL_LAB_PYTHON" -u scripts/run_closed_loop.py --inspire --ftp-elliptic --mission task05 --seed "$seed" --seconds 49 \
    --physics-dt .001 --control-dt .005 --randomize-start --walk --vision --record --physics-audit \
    --compact-contacts --no-json-mirror --output "$out" >"logs/$name.log" 2>&1 || status=$?
if [[ -s "$out/summary.json" && -s "$out/control.jsonl" ]]; then
    python scripts/ftp_tracking.py "$out"
    if grep -qm1 ftp_targets "$out/control.jsonl"; then
        "$VISUAL_LAB_PYTHON" scripts/ftp_clearance.py "$out"
    fi
    python scripts/ftp_mission_evidence.py "$out"
fi
exit "$status"
