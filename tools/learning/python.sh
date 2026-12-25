#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
sim_site=$(find runtime/IsaacLab-v3.0.0-EA/.venv/lib -maxdepth 2 -name site-packages -print -quit)
overlay=$(find runtime/learning/lib -maxdepth 2 -name site-packages -print -quit)
lerobot_src=${LEARNING_LEROBOT_SRC:-runtime/learning-sources/lerobot/src}
export PYTHONPATH="$PWD/$overlay:$PWD/$lerobot_src:$PWD/$sim_site:$PWD"
exec runtime/learning/bin/python "$@"
