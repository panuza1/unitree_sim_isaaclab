"""Summarize a guarded grasp replay and verify that its video decodes."""
import csv
import hashlib
import json
import math
import sys
from pathlib import Path

import cv2


def peak(rows, field):
    return max(float(row[field]) for row in rows)


def final_window(rows):
    window = rows[-40:]
    if len(window) < 40:
        return None
    bounds = [float(row["load_bound_N"]) for row in window]
    signed = []
    for row in window:
        patches = json.loads(row["patches"])
        signed.append(sum(abs(patch["normal_force_N"]) * max(0, direction +
            math.sqrt(max(0, 1 - direction ** 2))) for patch in patches
            for direction in [math.copysign(1, patch["normal_force_N"]) * patch["normal_world"][2]]))
    return {"samples": len(window),
            "opposing_samples": sum(row["opposing"] == "True" for row in window),
            "generous_load_bound_N": [min(bounds), max(bounds)],
            "directional_bound_at_mu_1_N": [min(signed), max(signed)]}


def video_metrics(path):
    cap = cv2.VideoCapture(str(path))
    fps = cap.get(cv2.CAP_PROP_FPS)
    frames = 0
    try:
        while cap.read()[0]:
            frames += 1
    finally:
        cap.release()
    if not frames or fps <= 0:
        raise ValueError(f"Could not decode video at {path}")
    with path.open("rb") as video:
        digest = hashlib.file_digest(video, "sha256").hexdigest()
    return {"frames": frames, "frames_per_second": fps, "sha256": digest}


root = Path(sys.argv[1])
with (root / "trial.jsonl").open() as trace:
    events = [event for line in trace if (event := json.loads(line))["type"].startswith(
        ("step2b_", "step3_", "step3c_audit"))]
with (root / "trial.csv").open() as replay:
    approach = list(csv.DictReader(replay))
grasp_path = root / "grasp-lift.csv"
rows = []
if grasp_path.exists():
    with grasp_path.open() as grasp:
        rows = list(csv.DictReader(grasp))
phases = {}
for phase in dict.fromkeys(row["phase"] for row in rows):
    samples = [row for row in rows if row["phase"] == phase]
    phases[phase] = {
        "samples": len(samples),
        "opposing_samples": sum(row["opposing"] == "True" for row in samples),
        **{f"peak_{field}": peak(samples, field) for field in
           ("hand_N", "wrist_N", "unintended_N", "bottle_drift_mm", "penetration_mm",
            "load_bound_N", "bottom_lift_mm", "slip_mm", "limit_overshoot_rad")},
        "settled_tcp_error_mm": float(samples[-1]["tcp_error_mm"]),
        "settled_arm_waist_error_rad": float(samples[-1]["arm_waist_error_rad"]),
    }
    if phase == "close":
        phases[phase]["last_40"] = final_window(samples)

summary = {
    "passed_lift_and_hold": any(e["type"] == "step3_result" and e["passed"] for e in events),
    "events": events,
    "staging": {"samples": len(approach),
                "peak_bottle_displacement_mm": peak(approach, "displacement_mm"),
                "peak_robot_contact_N": peak(approach, "robot_N")},
    "phases": phases,
    "video": video_metrics(root / "trial.avi"),
}
(root / "metrics.json").write_text(json.dumps(summary, indent=2) + "\n")
print(json.dumps({key: value for key, value in summary.items() if key != "events"}, indent=2))
