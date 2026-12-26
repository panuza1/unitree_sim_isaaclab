#!/bin/bash
set -eu
cd "$(dirname "$0")/../../../.."
stage=results/v3/P3.02/step3i-search
prior=results/v3/P3.02/step3h-geometry
case_name=$1
out="$stage-$case_name"
assets=assets/robots/g1-23-inspire-dfx/independent-drives
test -f "$stage/$case_name/plan.json"
test -f "$stage/$case_name/short.json"
mkdir "$out"
cp "$stage/$case_name/plan.json" "$stage/$case_name/short.json" "$out/"
set -o noclobber
exec > "$out/trial.log" 2>&1
exec env OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1 PYTHONPATH="$PWD" \
    runtime/IsaacLab-v3.0.0-EA/.venv/bin/python "$prior/replay_geometry.py" \
    --usd "$assets/full.usd/full/full.usda" --drive-manifest "$assets/full.mounts.json" \
    --table-usd assets/objects/PackingTable/PackingTable.usd --trace "$out/trial.jsonl" \
    --csv "$out/trial.csv" --video "$out/trial.avi" --seeds 0,1,2 --grasp-lift
