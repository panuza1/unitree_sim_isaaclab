#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
xr_dir=${XR_TELEOP_DIR:-"$PWD/../xr_teleoperate"}
xr_python=${XR_PYTHON:-"$HOME/miniconda3/envs/tv/bin/python"}
export PYTHONNOUSERSITE=1
export PYTHONPATH="$PWD/runtime/learning-xr-overlay:$PWD:$xr_dir:$xr_dir/teleop/teleimager/src:$xr_dir/teleop/televuer/src:$PWD/../unitree_sdk2_python${PYTHONPATH:+:$PYTHONPATH}"
exec "$xr_python" "$@"
