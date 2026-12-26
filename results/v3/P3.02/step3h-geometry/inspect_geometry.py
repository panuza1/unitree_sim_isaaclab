"""Inspect authored hand geometry at the measured pose and candidate close targets."""
import csv
import json
from pathlib import Path
import sys

root = Path(__file__).resolve().parent
baseline = root.parent / "step3f-leverage"
source = baseline / "screen.py"
setup, _ = source.read_text().split("\nrecords = []", 1)
saved_argv = sys.argv
sys.argv = [str(source)]
try:
    model = {"__file__": str(source)}
    exec(compile(setup, str(source), "exec"), model)
finally:
    sys.argv = saved_argv
c = model["context"]
np, digits, witness = c["np"], c["fingers"], c["digit_witness"]
plan = json.loads((baseline / "plan.json").read_text())
with (baseline / "grasp-lift.csv").open() as stream:
    rows = list(csv.DictReader(stream))
preclose = [r for r in rows if r["phase"] == "final_approach"][-1]
settled = rows[-1]
inv = np.linalg.inv(c["base"])
palm = inv @ np.array(json.loads(preclose["palm_world"]))
command = plan["close_values_rad"]


def gaps(pose, targets, actual=None):
    return {name: (1000 * item[0], 1000 * item[1], item[2].tolist())
            for name, shapes in digits(targets, actual).items()
            if (item := witness(pose, shapes))[2] is not None}


if __name__ == "__main__":
    for label, pose, values, actual in (
        ("IK target", np.array(plan["approach"]["achieved_base"]), command, None),
        ("Measured palm / targets", palm, command, None),
        ("Measured palm / measured close",
         inv @ np.array(json.loads(settled["palm_world"])), command,
         json.loads(settled["finger_rad"])),
    ):
        print(label, json.dumps(gaps(pose, values, actual), indent=2))
    for extra in (0.025, 0.05, 0.10, 0.15, 0.25):
        q = [a + extra if i < 3 else a for i, a in enumerate(command)]
        print("Opposing flexion", extra, {k: round(r[0], 2) for k, r in gaps(palm, q).items()})
    for yaw in np.linspace(.35, .95, 13):
        for pitch in (.40, .45, .50):
            q = [*command[:4], pitch, float(yaw)]
            g = gaps(palm, q)
            if g["thumb"][0] < 2 and abs(g["thumb"][1]) < 175:
                print("Thumb", pitch, round(yaw, 2), [round(x, 2) for x in g["thumb"][:2]])
