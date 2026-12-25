#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
asset="$PWD"/assets/robots/g1-23-inspire-dfx/independent-drives
export OMNI_KIT_ACCEPT_EULA=YES LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1 PYTHONPATH="$PWD"
exec runtime/IsaacLab-v3.0.0-EA/.venv/bin/python tools/g123_dfx_sim_smoke.py \
  --usd "$asset/full.usd/full/full.usda" --drive-manifest "$asset/full.mounts.json" \
  --fixture-action "$1" --trace "$2" --steps 2000 --label learning_fixture
