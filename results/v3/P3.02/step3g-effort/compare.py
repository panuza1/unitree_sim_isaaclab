"""Compare the same seed, approach and close using recorded PhysX telemetry."""
import csv
import hashlib
import json
from pathlib import Path
from statistics import mean

root = Path(__file__).resolve().parent
baseline = root.parent / "step3f-leverage"


def describe(values):
    return {"min": min(values), "mean": mean(values), "max": max(values)}


def window(rows, limit):
    applied = [json.loads(row["finger_effort_est_Nm"]) for row in rows]
    clipped = {joint: sum(abs(sample[joint]) >= limit - 1e-6 for sample in applied)
               for joint in applied[0]}
    contacts = [json.loads(row["finger_forces_N"]) for row in rows]
    forces = {}
    for digit in ("thumb", "index", "middle", "ring", "pinky"):
        forces[digit] = describe([sum(value for path, value in sample.items()
                                      if path.split("/")[-1].startswith(f"L_{digit}_"))
                                  for sample in contacts])
    friction_z = [sum(patch["vector_N"][2] for patch in json.loads(row["friction_patches"]))
                  for row in rows]
    normal_z = [sum(patch["normal_force_world_N"][2] for patch in json.loads(row["patches"]))
                for row in rows]
    return {
        "ticks": len(rows),
        "opposing_ticks": sum(row["opposing"] == "True" for row in rows),
        "estimated_saturated_joint_ticks": clipped,
        "estimated_saturation_fraction": sum(clipped.values()) / (len(rows) * len(clipped)),
        "digit_normal_N": forces,
        "reported_vertical_contact_N": describe([a + b for a, b in zip(normal_z, friction_z)]),
        **{name: describe([float(row[name]) for row in rows]) for name in
           ("hand_N", "load_bound_N", "bottle_drift_mm", "bottle_tip_deg", "penetration_mm",
            "unintended_N", "wrist_N", "height_mm")},
        "final_tcp_error_mm": float(rows[-1]["tcp_error_mm"]),
        "final_arm_waist_error_rad": float(rows[-1]["arm_waist_error_rad"]),
    }


def summarize(directory, limit):
    with (directory / "grasp-lift.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    close = [row for row in rows if row["phase"] == "close"]
    assert len(close) == 1040
    with (directory / "trial.jsonl").open() as stream:
        events = [json.loads(line) for line in stream]
    audit = next(event for event in events if event["type"] == "step3c_audit")
    assert set(audit["effort_limits"].values()) == {limit}
    return {"weight_N": audit["weight_N"], "close": window(close, limit),
            "settled": window(close[-40:], limit),
            "phases": list(dict.fromkeys(row["phase"] for row in rows)),
            "outcome": [event for event in events if event["type"].startswith("step3_")]}


with (root / "trial.jsonl").open() as stream:
    checks = {event["phase"]: event["limits_Nm"] for line in stream
              if (event := json.loads(line))["type"] == "effort_check"}
assert checks["baseline"] == checks["restored"]
changed = {name for name, value in checks["test"].items() if value != checks["baseline"][name]}
assert len(changed) == 12 and all(name.startswith("L_") and checks["test"][name] == 2
                                  and checks["baseline"][name] == 1 for name in changed)
result = {"readback_Nm": checks, "input_sha256": {}}
for filename in ("plan.json", "short.json"):
    data = (root / filename).read_bytes()
    assert data == (baseline / filename).read_bytes()
    result["input_sha256"][filename] = hashlib.sha256(data).hexdigest()
for directory, limit in ((baseline, 1), (root, 2)):
    result[str(limit)] = summarize(directory, limit)
(root / "comparison.json").write_text(json.dumps(result, indent=2) + "\n")
