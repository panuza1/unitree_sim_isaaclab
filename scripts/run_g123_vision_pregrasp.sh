#!/usr/bin/env bash
set -euo pipefail
if [[ $# -ne 2 ]]; then
  echo "Usage: $0 CONFIG_JSON NEW_OUTPUT_DIRECTORY" >&2
  exit 2
fi
config=$(realpath "$1")
output=$(realpath -m "$2")
cd "$(dirname "$0")/.."
root=$PWD
shared=$(realpath "${G123_SHARED_ROOT:-$root/../humanoid-vla}")
export G123_SHARED_ROOT="$shared"
asset="$shared/assets/robots/g1-23-inspire-dfx/independent-drives"
runtime="$shared/runtime/IsaacLab-v3.0.0-EA"
table="$shared/assets/objects/PackingTable/PackingTable.usd"
usd="$asset/full.usd/full/full.usda"
manifest="$asset/full.mounts.json"
if [[ ! -x "$runtime/.venv/bin/python" || ! -f "$usd" || ! -f "$manifest" || ! -f "$table" ]]; then
  echo "Existing GB10 runtime or frozen tabletop assets missing under $shared" >&2
  exit 1
fi
mkdir "$output"
cp "$config" "$output/config.json"
export OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1 PYTHONPATH="$root"
sha256sum "$usd" "$manifest" "$table" tools/{g123_p301_pregrasp,g123_rgbd,g123_ik_bridge,g123_ik_validation,dfx_drive_mapping}.py > "$output/inputs.sha256"
flock /tmp/jeng-gb10-gpu.lock "$runtime/.venv/bin/python" tools/g123_p301_pregrasp.py \
  --usd "$usd" --drive-manifest "$manifest" --table-usd "$table" \
  --trace "$output/trace.jsonl" --video "$output/reaches.avi" --vision "$output/config.json" \
  > "$output/run.log" 2>&1

if ! rg -q '^VISION_RESULT ' "$output/run.log"; then
  echo "Vision run aborted. See $output/run.log and $output/trace.jsonl" >&2
  exit 1
fi
