#!/bin/bash
set -eu
cd "$(dirname "$0")/../../../.."
out=results/v3/P3.02/step3g-effort
baseline=results/v3/P3.02/step3f-leverage
assets=assets/robots/g1-23-inspire-dfx/independent-drives
if [[ -e "$out/comparison.json" || -e "$out/trial.jsonl" ]]; then
    echo "Existing sensitivity test recorded. Refusing to repeat it." >&2
    exit 1
fi
mkdir "$out/started"
cp "$baseline/short.json" "$baseline/plan.json" "$out/"
set -o noclobber
exec > "$out/trial.log" 2>&1
exec env OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1 PYTHONPATH="$PWD" \
    runtime/IsaacLab-v3.0.0-EA/.venv/bin/python "$out/sensitivity.py" \
    --usd "$assets/full.usd/full/full.usda" --drive-manifest "$assets/full.mounts.json" \
    --table-usd assets/objects/PackingTable/PackingTable.usd --trace "$out/trial.jsonl" \
    --csv "$out/trial.csv" --video "$out/trial.avi" --seeds 0,1,2 --grasp-lift
