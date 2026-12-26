"""Summarize a vision trial trace and encode its per-trial videos on CPU."""
import argparse
import hashlib
import json
from pathlib import Path
from statistics import mean

import av


def encode(source, output, trials):
    with av.open(str(source)) as recording:
        stream = recording.streams.video[0]
        frames = iter(recording.decode(video=0))
        cursor = 0
        for trial in trials:
            start, stop = trial["video_frames"]
            if start != cursor or stop <= start:
                raise ValueError("Broken trial frame boundaries")
            filename = f"trial-{trial['trial'] + 1:02d}.mp4"
            with av.open(str(output / filename), "w") as clip:
                encoder = clip.add_stream("libx264", rate=stream.average_rate)
                encoder.width = stream.width
                encoder.height = stream.height
                encoder.pix_fmt = "yuv420p"
                encoder.options = {"crf": "23", "preset": "fast"}
                for index in range(stop - start):
                    frame = next(frames)
                    frame.pts = index
                    frame.time_base = 1 / stream.average_rate
                    for packet in encoder.encode(frame):
                        clip.mux(packet)
                for packet in encoder.encode():
                    clip.mux(packet)
            with av.open(str(output / filename)) as clip:
                if sum(1 for _ in clip.decode(video=0)) != stop - start:
                    raise ValueError(f"Truncated {filename}")
            cursor = stop
            trial["video"] = filename
        if next(frames, None) is not None:
            raise ValueError("Unattributed frames in capture")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    config = json.loads((args.run / "config.json").read_text())
    trace = args.run / "trace.jsonl"
    events = [json.loads(line) for line in trace.read_text().splitlines()]
    trials = [event for event in events if event["type"] == "vision_trial"]
    summaries = [event for event in events if event["type"] == "vision_summary"]
    expected = len(config["positions_xy_m"])
    if len(summaries) != 1 or len(trials) != expected or len(trials) != summaries[0]["trials"]:
        raise ValueError("Run did not complete the requested grid")
    if [trial["trial"] for trial in trials] != list(range(expected)):
        raise ValueError("Trial indices are not contiguous")
    passed = sum(trial["status"] == "pass" for trial in trials)
    if passed != summaries[0]["passed"]:
        raise ValueError("Pass counts differ")
    args.output.mkdir(parents=True, exist_ok=False)
    encode(args.run / "reaches.avi", args.output, trials)
    stats = {}
    for key in ("localization_error_m", "task_reach_error_m", "peak_contact_force_N", "object_drift_m"):
        values = [trial[key] for trial in trials if key in trial]
        stats[key] = {"count": len(values), "mean": mean(values), "max": max(values)} if values else {"count": 0}
    metrics = {"trials": expected, "passed": passed, "success_rate": passed / expected,
               "single_bottle_detections": sum(len(trial["detections"]) == 1 for trial in trials),
               "reaches_completed": stats["task_reach_error_m"]["count"],
               "thresholds": {"localization_m": 0.02, "left_and_right_tracking_m": 0.02,
                              "task_reach_m": 0.02, "contact_force_N": 1e-5, "object_drift_m": 0.002},
               "stats": stats, "trace_sha256": hashlib.sha256(trace.read_bytes()).hexdigest(),
               "trial_metrics": trials}
    (args.output / "metrics.json").write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
