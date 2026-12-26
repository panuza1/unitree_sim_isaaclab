#!/bin/bash
set -eu
cd "$(dirname "$0")/../../../.."
stage=results/v3/P3.02/step3h-geometry
out="$stage-$1"
assets=assets/robots/g1-23-inspire-dfx/independent-drives
test -f "$out/plan.json"
test -f "$out/short.json"
set -o noclobber
exec > "$out/trial.log" 2>&1
exec env OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1 PYTHONPATH="$PWD" \
    runtime/IsaacLab-v3.0.0-EA/.venv/bin/python "$stage/replay_geometry.py" \
    --usd "$assets/full.usd/full/full.usda" --drive-manifest "$assets/full.mounts.json" \
    --table-usd assets/objects/PackingTable/PackingTable.usd \
    --trace "$out/trial.jsonl" --csv "$out/trial.csv" --video "$out/trial.avi" \
    --seeds 0,1,2 --grasp-lift
