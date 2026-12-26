#!/bin/bash
set -eu
cd "$(dirname "$0")/../../../.."
stage=results/v3/P3.02/step3i-search
out="$stage-$1"
test -s "$out/trial.log"
rg -q 'P301_ERROR|STEP3C_PASS' "$out/trial.log"
runtime/IsaacLab-v3.0.0-EA/.venv/bin/python results/v3/P3.02/step3f-leverage/metrics.py "$out"
gst-launch-1.0 -q filesrc location="$out/trial.avi" ! avidemux ! jpegdec ! videoconvert \
    ! vp8enc deadline=1 cq-level=24 end-usage=cq ! webmmux ! filesink location="$out/trial.webm"
for filename in trial.jsonl trial.log contact-audit.jsonl grasp-lift.csv; do
    if [[ -f "$out/$filename" ]]; then
        gzip -n -c "$out/$filename" > "$out/$filename.gz"
        gzip -t "$out/$filename.gz"
    fi
done
/usr/bin/python3 "$stage/verify_video.py" "$out"
