"""Choose controlled closure and palm corrections around the verified side grasp."""
import argparse
import csv
from collections import Counter
import itertools
import json
import math

from inspect_geometry import baseline, c, command, gaps, np, palm, plan, root

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("condition", choices=("closure", "opposition", "lower-palm", "lower-palm-closure"))
args = parser.parse_args()
route = json.loads((baseline / "short.json").read_text())
arm = route["candidates"][0]
samples = arm["samples"]
lift = plan["lift_samples"]
pose_correction = np.linalg.inv(np.array(samples[-1]["achieved_base"])) @ palm


def allowed_sweep(approach, lift, measured, values):
    closure = [list(alpha * np.array(values)) for alpha in np.linspace(0, 1, 31)]
    # The target hulls may overlap a fixed bottle because the drive is
    # position-controlled. Measured PhysX penetration keeps its 2 mm gate.
    deepest = min(item[0] for state in closure for item in gaps(measured, state).values())
    if deepest < -7:
        return None
    states = [(approach["joints"], state) for state in closure]
    states += [(waypoint["joints"], values) for waypoint in lift]
    if any(c["self_collision"](joints, state) for joints, state in states):
        return None
    clearance = min(c["table_clearance"](joints, state) for joints, state in states)
    if clearance <= 0:
        return None
    return {"contact_proxy_min_gap_mm": deepest, "table_min_mm": clearance * 1000}


def optimize_targets(measured, minimum_pitch):
    # Seek a pair of digits closer to the thumb's contact height.
    # Reject end-cap witnesses and screen the entire closure for collision.
    digit_options = {}
    for digit, options in c["options"].items():
        eligible = []
        for values, shapes in options:
            gap, axial, normal, _ = c["digit_witness"](measured, shapes)
            if -0.005 <= gap <= -0.001 and abs(axial) <= 0.165 and normal is not None:
                eligible.append((values, gap, axial, normal))
        digit_options[digit] = eligible

    for thumb in digit_options["thumb"]:
        if thumb[0][4] < minimum_pitch:
            continue
        active = {}
        for digit in ("index", "middle", "ring", "pinky"):
            matches = [item for item in digit_options[digit] if item[3] @ thumb[3] < -0.40]
            if matches:
                active[digit] = min(matches, key=lambda m: abs(m[1] + .003))
        groups = itertools.combinations(active, 2)
        for pair in groups:
            if len(pair) < 2:
                continue
            items = [active[digit] for digit in pair]
            axial_span = max(abs(item[2] - thumb[2]) for item in items)
            if axial_span > .065:
                continue
            opposition = -np.mean([item[3] @ thumb[3] for item in items])
            close = np.array(thumb[0]) + np.sum([item[0] for item in items], axis=0)
            score = opposition - 7 * axial_span
            yield (float(score), close.tolist(), list(pair), float(axial_span))


def arm_correction(lower_palm):
    ref = np.array(samples[-1]["target_base"])
    names = c["names"]
    start = np.array([samples[-1]["joints"][n] for n in names])
    candidates = []
    rejected = Counter()
    heights = (-.012, -.010, -.007, -.005) if lower_palm else (-.030, -.020, -.010, 0)
    for dx, dy, dz in itertools.product((-.004, 0, .004), (-.015, -.008, 0, .008, .015), heights):
        target = ref.copy()
        target[:3, 3] += ref[:3, :3] @ [dx, dy, 0] + [0, 0, dz]
        try:
            _, end = c["solve"](target, start)
        except RuntimeError:
            continue
        if not valid(end) or end["palm_gap_m"] < .008:
            continue
        measured = np.array(end["achieved_base"]) @ pose_correction
        for score, values, active, span in optimize_targets(measured, .25 if lower_palm else 0):
            candidates.append((score, target, end, measured, values, active, span))
    print(f"Opposition combinations: {len(candidates)}", flush=True)
    for score, target, end, measured, values, active, span in sorted(
        candidates, reverse=True, key=lambda item: item[0]
    ):
        q = np.array([end["joints"][n] for n in names])
        transitions = [end]
        for height in range(5, 51, 5):
            lifted = target.copy()
            lifted[:3, 3] += [0, 0, height / 1000]
            try:
                q, entry = c["solve"](lifted, q)
            except RuntimeError:
                break
            if not valid(entry, open_hand=False):
                break
            transitions.append(entry)
        if len(transitions) != 11:
            rejected["lift planning"] += 1
            continue
        # The last original approach pose is held open. Check every
        # interpolated arm/waist configuration to the corrected final pose.
        end_q = np.array([end["joints"][n] for n in names])
        for alpha in np.linspace(0, 1, 41):
            state = start + alpha * (end_q - start)
            clearance = c["clearance"](state)
            if min(clearance["table_min_m"], clearance["cylinder_min_m"]) <= 0:
                break
            if c["self_collision"](dict(zip(names, state)), [0] * 6):
                break
        else:
            screen = allowed_sweep(end, transitions[1:], measured, values)
            if screen:
                screen.update(predicted_opposing_digits=active, axial_span_mm=1000 * span,
                              translation_base_mm=(1000 * (target[:3, 3] - ref[:3, 3])).tolist())
                return end, transitions[1:], values, screen
            rejected["closed sweep"] += 1
            continue
        rejected["open sweep"] += 1
    raise RuntimeError(f"No screened opposition correction: {dict(rejected)}")


def valid(waypoint, open_hand=True):
    return (waypoint["limits_pass"] and waypoint["e1_mm"] <= 5
            and waypoint["upright_deg"] <= 20 and waypoint["alignment_deg"] <= 25
            and waypoint["table_min_m"] > 0
            and (not open_hand or waypoint["cylinder_min_m"] > 0))


if args.condition == "closure":
    approach = samples[-1]
    targets = [1.10, 1.075, 1.025, 0.0, 0.5, 0.6]
    qualification = allowed_sweep(approach, lift, palm, targets)
    if qualification is None:
        raise RuntimeError("Closure correction failed clearance screen")
elif args.condition == "lower-palm-closure":
    lower_dir = root.with_name(f"{root.name}-lower-palm")
    previous = json.loads((lower_dir / "plan.json").read_text())
    approach, lift = previous["approach"], previous["lift_samples"]
    with (lower_dir / "grasp-lift.csv").open() as stream:
        preclose = [row for row in csv.DictReader(stream) if row["phase"] == "final_approach"][-1]
    measured = np.linalg.inv(c["base"]) @ np.array(json.loads(preclose["palm_world"]))
    thumb_values = previous["close_values_rad"][4:]
    candidates = []
    for pinky, ring, middle in itertools.product((1.025, 1.05, 1.075, 1.10),
                                                (1.05, 1.075, 1.10), (1.025, 1.05, 1.075)):
        values = [pinky, ring, middle, 0.0, *thumb_values]
        witnesses = gaps(measured, values)
        finger_gaps = [witnesses[d][0] for d in ("pinky", "ring", "middle")]
        if all(-7 <= gap <= -1 for gap in finger_gaps):
            candidates.append((max(finger_gaps), values))
    for _, targets in sorted(candidates):
        qualification = allowed_sweep(approach, lift, measured, targets)
        if qualification:
            qualification["translation_base_mm"] = previous["qualification"]["translation_base_mm"]
            break
    else:
        raise RuntimeError("No screened three-finger closure at the lowered palm pose")
else:
    approach, lift, targets, qualification = arm_correction(args.condition == "lower-palm")

updated = dict(plan, approach=approach, lift_samples=lift, lift=lift[-1],
               close_values_rad=targets, close_ramp_steps=math.ceil(800 * max(targets)),
               qualification=qualification)
out = root.with_name(f"{root.name}-{args.condition}")
out.mkdir(exist_ok=True)
if (out / "trial.log").exists():
    raise RuntimeError("This case already has trial evidence")
for name, payload in (("plan.json", updated), ("short.json", route)):
    (out / name).write_text(json.dumps(payload, indent=2) + "\n")
print(json.dumps({"targets_rad": targets, **qualification}, indent=2))
