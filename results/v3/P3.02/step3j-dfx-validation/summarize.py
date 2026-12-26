"""Summarize the constrained cylinder test, retaining aborted runs as partial."""
import json
import math
from pathlib import Path
from statistics import mean

root = Path(__file__).resolve().parent
with (root / "fixed-cylinder.jsonl").open() as stream:
    setup, *rows = map(json.loads, stream)
plan = json.loads((root.parent / "step3h-geometry-closure/plan.json").read_text())
close = [row for row in rows if row["step"] >= 0]
complete = len(close) == plan["close_ramp_steps"] + 200 and all(
    row["excursion_rad"] <= .001 and row["penetration_mm"] <= 2 for row in close)
window = close[-40:] if complete else []
metrics = {"setup": setup, "completed_close": complete, "closed_ticks": len(close),
           "peak_bound_N": max(row["bound_N"] for row in close),
           "maximum_palm_shift_mm": 1000 * max(row["palm_shift_m"] for row in rows),
           "peak_penetration_mm": max(row["penetration_mm"] for row in close),
           "max_joint_excursion_rad": max(row["excursion_rad"] for row in close)}
if window:
    bounds = [row["bound_N"] for row in window]
    forces = [[math.hypot(*value) for value in row["per_link_normal_N"]] for row in window]
    digit_names = ("thumb", "index", "middle", "ring", "pinky")
    digits = {name: [sum(force for path, force in zip(setup["paths"], tick)
                         if path.split("/")[-1].startswith(f"L_{name}_"))
                     for tick in forces] for name in digit_names}
    metrics.update(settled_bound_N=[min(bounds), mean(bounds), max(bounds)],
                   settled_normal_magnitudes_N={k: mean(v) for k, v in digits.items()},
                   settled_opposition_ticks=sum(t > .01 and sum(v > .01 for v in other) >= 2
                                                for t, *other in zip(*(digits[n] for n in digit_names))),
                   final_joints={n: dict(zip(("actual_rad", "target_rad", "estimated_torque_Nm"), triplet))
                                 for n, triplet in zip(setup["joint_names"], zip(
                                     close[-1]["actual_rad"], close[-1]["target_rad"],
                                     close[-1]["estimated_torque_Nm"]))})
(root / "metrics.json").write_text(json.dumps(metrics, indent=2) + "\n")
print({key: value for key, value in metrics.items() if key not in ("setup", "final_joints")})
