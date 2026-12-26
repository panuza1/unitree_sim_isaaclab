"""Rank the completed trials by sustained upward load and contact validity."""
import csv
import gzip
import json
from pathlib import Path
from statistics import mean

root = Path(__file__).resolve().parent
screen = json.loads((root / "screen.json").read_text())
baseline = root.parent / "step3h-geometry-closure"


def analyze(directory):
    with gzip.open(directory / "grasp-lift.csv.gz", "rt") as stream:
        rows = list(csv.DictReader(stream))
    with gzip.open(directory / "trial.jsonl.gz", "rt") as stream:
        events = [json.loads(line) for line in stream]
    plan = json.loads((directory / "plan.json").read_text())
    by_type = {row["type"]: row for row in events}
    close = [row for row in rows if row["phase"] == "close"]
    stable = (len(close) == plan["close_ramp_steps"] + 200)
    window = close[-40:] if stable else []
    opposition = sum(row["opposing"] == "True" for row in window)
    peak = {key: max((float(row[key]) for row in rows), default=0.0)
            for key in ("unintended_N", "wrist_N", "limit_overshoot_rad", "penetration_mm",
                        "bottle_drift_mm", "load_bound_N", "hand_N")}
    result = {
        "close_ticks": len(close), "stable_window_ticks": len(window),
        "opposition_ticks": opposition, "peak": peak,
        "grasp_targets_rad": plan["close_values_rad"],
        "stop": next((name for name in ("step3_result", "step3_load_gate", "step3_grasp_missing",
                                        "step3_abort", "step2b_abort") if name in by_type), "other"),
        "lift_hold_pass": bool(by_type.get("step3_result", {}).get("passed")),
        "effort_check": by_type["geometry_effort_readback"],
        "weight_N": by_type.get("step3c_audit", {}).get("weight_N"),
    }
    if "step3_abort" in by_type:
        abort = by_type["step3_abort"]
        result["abort"] = {key: abort[key] for key in ("phase", "step", "limit_overshoot_rad",
                          "wrist_N", "unintended_N", "penetration_mm", "bottle_speed_m_s",
                          "bottle_tip_deg")}
    if close:
        contact_times = {}
        for row in close:
            by_link = json.loads(row["finger_forces_N"])
            for digit in ("thumb", "index", "middle", "ring", "pinky"):
                force = sum(value for path, value in by_link.items()
                            if path.split("/")[-1].startswith(f"L_{digit}_"))
                if force > .01:
                    contact_times.setdefault(digit, float(row["time_s"]))
        peak_row = max(close, key=lambda row: float(row["load_bound_N"]))
        result["first_digit_contact_s"] = contact_times
        result["peak_load_tick"] = {
            "time_s": float(peak_row["time_s"]),
            "opposition": peak_row["opposing"] == "True",
            "bottle_drift_mm": float(peak_row["bottle_drift_mm"]),
            "normal_vertical_N": sum(p["normal_force_world_N"][2]
                                     for p in json.loads(peak_row["patches"])),
            "friction_vertical_N": sum(p["vector_N"][2]
                                       for p in json.loads(peak_row["friction_patches"])),
        }
    if window:
        bounds = [float(row["load_bound_N"]) for row in window]
        normal = [sum(abs(patch["normal_force_N"]) for patch in json.loads(row["patches"]))
                  for row in window]
        result["settled"] = {"min_upward_bound_N": min(bounds), "mean_upward_bound_N": mean(bounds),
                             "max_upward_bound_N": max(bounds),
                             "mean_patch_normal_N": mean(normal)}
    return result


trials = {"baseline": analyze(baseline)}
for directory in sorted(root.parent.glob(f"{root.name}-*")):
    if (directory / "grasp-lift.csv.gz").exists() and (directory / "trial.jsonl.gz").exists():
        trials[directory.name.removeprefix(root.name + "-")] = analyze(directory)
eligible = {name: row for name, row in trials.items()
            if row["opposition_ticks"] == 40 and row["peak"]["unintended_N"] == 0
            and row["peak"]["wrist_N"] == 0 and row["stop"] != "step3_abort"}
ranked = sorted(eligible, key=lambda name: eligible[name]["settled"]["min_upward_bound_N"],
                reverse=True)
summary = {"trials": trials, "contact_valid_rank": ranked,
           "screened_candidates": [item["case"] for item in screen["selected"]]}
(root / "comparison.json").write_text(json.dumps(summary, indent=2) + "\n")
for name, row in trials.items():
    print(name, row["stop"], row["opposition_ticks"], row.get("settled"), row.get("abort"))
