#!/bin/bash
set -eu
cd "$(dirname "$0")/../../../.."
stage=results/v3/P3.02/step3f-leverage
prior=results/v3/P3.02/step3e-side-power
screen=${1:-"$stage/screen.json"}
out=$(mktemp -d results/v3/P3.02/step3f-replay.XXXXXX)
printf 'Replay artifacts: %s\n' "$out"
cp "$screen" "$out/screen.json"
object_xy=$(python3 - "$out" "$prior" <<'PY'
import contextlib
import json
from pathlib import Path
import sys

out, prior = map(Path, sys.argv[1:])
screen = json.loads((out / "screen.json").read_text())
route = json.loads((prior / "short.json").read_text())
dx, dy, _ = screen.get("fixture_offset_world_m", (0, 0, 0))
if "bottle_world" in screen:
    route["bottle_world"] = screen["bottle_world"]
(out / "short.json").write_text(json.dumps(route))
source = prior / "build_plan.py"
with contextlib.redirect_stdout(sys.stderr):
    exec(compile(source.read_text(), str(source), "exec"), {"__file__": str(out / source.name)})
print(0.217 + dx, 0.210 + dy)
PY
)
read -r x y <<< "$object_xy"
env OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1 PYTHONPATH="$PWD" runtime/IsaacLab-v3.0.0-EA/.venv/bin/python "$prior/replay.py" --usd assets/robots/g1-23-inspire-dfx/independent-drives/full.usd/full/full.usda --drive-manifest assets/robots/g1-23-inspire-dfx/independent-drives/full.mounts.json --table-usd assets/objects/PackingTable/PackingTable.usd --trace "$out/trial.jsonl" --csv "$out/trial.csv" --video "$out/trial.avi" --object-x "$x" --object-y "$y" --seeds 0,1,2 --grasp-lift > "$out/trial.log" 2>&1
rg -q '^STEP3C_PASS$' "$out/trial.log"
