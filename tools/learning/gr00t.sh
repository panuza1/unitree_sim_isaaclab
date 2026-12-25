#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
export PYTHONPATH="$PWD/archive/source-Isaac-GR00T:$PWD"
export NO_ALBUMENTATIONS_UPDATE=1 HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1
export LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1
exec archive/phase1/runtime/gr00t-cu130/bin/python "$@"
