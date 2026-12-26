"""Screen deeper grasps with the existing side-grasp IK and collision checks."""
import argparse
import importlib.util
import itertools
import json
import logging
import math
import sys
import types
from pathlib import Path

root = Path(__file__).resolve().parent
previous = root.parent / "step3e-side-power"
source = previous / "screen-power.py"
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--offset", nargs=2, type=float, default=(0., 0.), metavar=("X_M", "Y_M"))
parser.add_argument("--minimum-palm-gap-mm", type=float, default=5.0)
parser.add_argument("--output", type=Path, default=root / "screen.json")
args = parser.parse_args()
output = args.output.resolve()
if output.parent != root:
    parser.error("Output must be in the Step 3F directory")
offset = (*args.offset, 0.0)
# The current upstream solve_ik validates the physical ten-joint arm vector.
# Load the saved simulation baseline used by 2B/3E for this eleven-joint
# offline solve. The live teleoperation checkout is untouched.
project = root.parents[3]
logging_shim = types.ModuleType("logging_mp")
logging_shim.getLogger = logging.getLogger
sys.modules["logging_mp"] = logging_shim
snapshot = project / "archive/source-xr_teleoperate"
sys.path.insert(0, str(snapshot))
spec = importlib.util.spec_from_file_location(
    "robot_arm_ik", snapshot / "teleop/robot_control/robot_arm_ik.py")
module = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = module
spec.loader.exec_module(module)
prefix, search = source.read_text().split("\nrecords = []", 1)
search, _ = search.split("\nresult = ", 1)
# Keep the same IK and geometry routines. Set the cylinder translation before
# the baseline builds its objective and collision model.
waist_source = root.parent / "step2b-waist/screen.py"
waist_code, _ = waist_source.read_text().split("\ncandidates = []", 1)
pose_line = "bottle = inv @ bottle_world"
assert waist_code.count(pose_line) == 1
waist_code = waist_code.replace(pose_line, f"bottle_world[:3, 3] += {offset!r}\n{pose_line}")
waist = {"__file__": str(waist_source)}
exec(compile(waist_code, str(waist_source), "exec"), waist)

hand_source = root.parent / "step3b-geometry/screen.py"
hand_code, _ = hand_source.read_text().split("# Bounded geometric offsets", 1)
hand_start = hand_code.index("np,json,pin,fcl =")
audit_start = hand_code.index('with (root/"baseline-channels.csv")')
choices_start = hand_code.index("# Independent digit envelopes.")
hand_end = hand_code.index("route=json.loads")
hand = {"env": waist, "itertools": itertools}
exec(compile(hand_code[hand_start:audit_start] + hand_code[choices_start:hand_end],
             str(hand_source), "exec"), hand)

context = {"root": previous, "g": hand, "json": json, "math": math}
prefix = prefix[prefix.index('np, pin, fcl ='):]
prefix = prefix.replace(
    'if -0.002 <= gap <= 0.001 and abs(axial) <= 0.165 and radial is not None:',
    'if -0.002 <= gap <= 0.0005 and abs(axial) <= 0.165 and radial is not None:')
# Reward a cross-section grip that can balance horizontal force without
# consuming as much of the friction budget on off-axis contact directions.
prefix = prefix.replace(
    'score = (len(paired), -abs(thumb["axial_m"]),',
    'score = (-min(float(thumb["radial"] @ item[1]["radial"]) for item in paired), len(paired),')
exec(compile(prefix, str(source), "exec"), context)
search = search.replace("make_target(azimuth, height)", "make_target(azimuth, height, standoff)")
exec(compile("def screen():\n    records = []\n" +
             "\n".join("    " + line for line in search.splitlines()) +
             "\n    return records\n", str(source), "exec"), context)

records = []
geometry = (((0.065, 0.105), (0.070, 0.105), (0.065, 0.095),
             (0.070, 0.095), (0.070, 0.115)) if offset == (0., 0., 0.) else
            ((0.060, 0.105), (0.065, 0.105), (0.070, 0.105), (0.065, 0.115)))
bearings = (66, 72, 78, 84) if offset == (0., 0., 0.) else (66, 75, 84, 93, 102)
for standoff, anchor in geometry:
    context.update(standoff=standoff, anchor=anchor,
                   azimuths=bearings, heights=(0.075, 0.085, 0.095, 0.105))
    batch = context["screen"]()
    for row in batch:
        row.update(standoff_m=standoff, anchor_m=anchor)
    records.extend(batch)
    print(f"standoff={standoff} anchor={anchor} passed={sum(bool(r.get('passed_offline')) for r in batch)}",
          flush=True)

def rank(row):
    hand = row["hand_geometry"]
    pairs = hand["opposing_fingers"]
    return (min(pair["thumb_radial_dot"] for pair in pairs),
            sum(pair["thumb_radial_dot"] for pair in pairs) / len(pairs),
            max(abs(pair["axial_m"] - hand["thumb"]["axial_m"]) for pair in pairs),
            -hand["contact_count"])

candidates = sorted((row for row in records if row.get("passed_offline") and
                     row["pose_gate_metrics"]["final_palm_gap_mm"] >= args.minimum_palm_gap_mm),
                    key=rank)
output.write_text(json.dumps({"passed": bool(candidates),
    "minimum_palm_gap_mm": args.minimum_palm_gap_mm, "fixture_offset_world_m": offset, "bottle_world": context["env"]["bottle_world"].tolist(),
    "selected": candidates[0] if candidates else None, "candidates": records}, indent=2) + "\n")
for row in candidates[:10]:
    print({key: row[key] for key in ("azimuth_deg", "height_above_bottle_center_m", "anchor_m", "standoff_m")},
          rank(row), row["hand_geometry"]["close_values_rad"], flush=True)
sys.exit(0 if candidates else 2)
