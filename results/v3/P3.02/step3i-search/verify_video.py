"""Verify each committed WebM against the original replay video metadata."""
import hashlib
import json
from pathlib import Path
import sys

import gi

gi.require_version("Gst", "1.0")
from gi.repository import Gst

root = Path(sys.argv[1])
video = root / "trial.webm"
path = root / "metrics.json"
metrics = json.loads(path.read_text())
Gst.init(None)
pipeline = Gst.parse_launch(
    "filesrc name=source ! matroskademux ! vp8dec ! appsink name=sink sync=false"
)
pipeline.get_by_name("source").set_property("location", str(video))
sink = pipeline.get_by_name("sink")
pipeline.set_state(Gst.State.PLAYING)
frames = 0
try:
    while sample := sink.emit("pull-sample"):
        valid, num, den = sample.get_caps().get_structure(0).get_fraction("framerate")
        assert valid and num / den == metrics["video"]["frames_per_second"]
        frames += 1
finally:
    pipeline.set_state(Gst.State.NULL)
assert frames == metrics["video"]["frames"] and frames > 0
metrics["video"]["webm_sha256"] = hashlib.sha256(video.read_bytes()).hexdigest()
path.write_text(json.dumps(metrics, indent=2) + "\n")
print(f"Decoded {frames} frames from {video}")
