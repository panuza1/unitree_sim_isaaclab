"""Screen a bounded palm-pose and DFX closure grid around the Step 3H winner."""
from collections import Counter
import csv
import gzip
from itertools import combinations, product
import json
import math
from pathlib import Path
import sys

from scipy.optimize import linprog
from scipy.spatial.transform import Rotation

root = Path(__file__).resolve().parent
sys.path.insert(0, str(root.parent / "step3h-geometry"))
from inspect_geometry import c, gaps, np, witness

baseline = root.parent / "step3h-geometry-closure"
plan = json.loads((baseline / "plan.json").read_text())
route = json.loads((baseline / "short.json").read_text())
with gzip.open(baseline / "grasp-lift.csv.gz", "rt") as stream:
    rows = list(csv.DictReader(stream))
ref = np.array(plan["approach"]["target_base"])
ref_fk = np.array(plan["approach"]["achieved_base"])
measured = np.linalg.inv(c["base"]) @ np.array(json.loads(
    [r for r in rows if r["phase"] == "final_approach"][-1]["palm_world"]))
pose_bias = np.linalg.inv(ref_fk) @ measured

names = c["names"]
start = np.array([plan["approach"]["joints"][name] for name in names])
waist = c["env"]
ik, ca = waist["ik"], waist["ca"]
goal_orientation = ik.opti.parameter(3, 3)
palm_rotation = ca.Function("search_palm_rotation", [ik.cq], [waist["frame"].rotation])
ik.opti.minimize(6000 * ca.sumsqr(waist["left_pos"]) + waist["left_cost"](ik.var_q)
                 + 0.02 * ik.regularization_cost + 0.1 * ik.smooth_cost
                 + 2 * ca.sumsqr(palm_rotation(ik.var_q) - goal_orientation))

gravity = 3.924
proxy_limit_mm = 11
offsets = tuple(product((-6, 0, 6), (-12, 0, 12), (-10, -4, 0, 8)))
rotations = (("x", -12), ("x", -6), ("x", 0), ("x", 6), ("x", 12), ("z", -8), ("z", 8))
rejections = Counter()
poses = []
pool = []
arm_left = [i for i, name in enumerate(names) if name.startswith("left_") or name.startswith("waist_")]


def solve(target, orientation, seed):
    ik.opti.set_value(goal_orientation, orientation)
    return c["solve"](target, seed)


def pose_rejection(waypoint, open_hand=True):
    if not waypoint["limits_pass"]:
        return "IK joint limits"
    if waypoint["e1_mm"] > 5:
        return "IK position residual"
    if waypoint["upright_deg"] > 20 or waypoint["alignment_deg"] > 25:
        return "alignment or upright limit"
    if waypoint["table_min_m"] <= 0:
        return "table collision"
    if open_hand and (waypoint["cylinder_min_m"] <= 0 or waypoint["palm_gap_m"] < .007):
        return "open-hand bottle clearance"
    return None


def target_options(pose, name):
    result = []
    for values, shapes in c["options"][name]:
        if name == "thumb" and values[4] < .10:
            continue
        gap, axial, radial, point = witness(pose, shapes)
        if -.0105 <= gap <= -.001 and abs(axial) <= .165 and radial is not None:
            result.append((values, -1000 * gap, axial, radial, np.array(point)))
    return result


def candidate_options(pose):
    fingers = {name: target_options(pose, name) for name in ("pinky", "ring", "middle", "index")}
    for thumb in target_options(pose, "thumb"):
        available = {}
        for name, options in fingers.items():
            choices = [item for item in options if item[3] @ thumb[3] <= -.35]
            if choices:
                available[name] = choices
        for size in (2, 3, 4):
            for group in combinations(available, size):
                for interference_mm in (4, 7, 10):
                    items = [min(available[name], key=lambda item: abs(item[1] - interference_mm))
                             for name in group]
                    points = [thumb, *items]
                    angles = [-float(item[3] @ thumb[3]) for item in items]
                    height_span = max(abs(item[2] - thumb[2]) for item in items)
                    # Ranking proxy for balanced contact interference and opposition.
                    # Only measured settled upward load ranks the simulations.
                    preload = min(thumb[1], sum(item[1] for item in items))
                    score = preload + .3 * size + np.mean(angles) - 25 * height_span
                    values = tuple(np.sum([item[0] for item in points], axis=0).tolist())
                    yield (float(score), group, values, points, height_span)


def required_normal(points):
    """Optimistic friction-pyramid equilibrium with no per-joint torque budget."""
    rays = []
    up = c["up"]
    for _, _, _, radial, point in points:
        tangent = np.cross(up, radial)
        tangent /= np.linalg.norm(tangent)
        vertical = np.cross(radial, tangent)
        for angle in np.linspace(0, 2 * np.pi, 8, endpoint=False):
            force = -radial + 1.5 * (math.cos(angle) * tangent + math.sin(angle) * vertical)
            moment = np.cross(point - c["center"], force)
            rays.append(np.r_[force, moment])
    solve_lp = linprog(np.ones(len(rays)), A_eq=np.array(rays).T,
                       b_eq=[0, 0, gravity, 0, 0, 0], bounds=(0, None), method="highs")
    return float(solve_lp.fun) if solve_lp.success else None


def try_candidate(record, values, measured_pose, target, orientation, approach):
    goal = np.array([approach["joints"][name] for name in names])
    for alpha in np.linspace(0, 1, 41):
        q = start + alpha * (goal - start)
        clearance = c["clearance"](q)
        if min(clearance["table_min_m"], clearance["cylinder_min_m"]) <= 0:
            return "approach sweep collision", None
        if c["self_collision"](dict(zip(names, q)), [0] * 6):
            return "approach sweep self-collision", None

    closure = [list(alpha * np.array(values)) for alpha in np.linspace(0, 1, 31)]
    deepest = min(item[0] for state in closure for item in gaps(measured_pose, state).values())
    record["deepest_fixed_pose_overlap_mm"] = max(0, -deepest)
    if deepest < -proxy_limit_mm:
        return "closure proxy overlap", None
    for state in closure:
        if c["self_collision"](approach["joints"], state):
            return "closure self-collision", None
        if c["table_clearance"](approach["joints"], state) <= 0:
            return "closure table collision", None

    lift = []
    q = goal
    for height in range(5, 51, 5):
        target_at_height = target.copy()
        target_at_height[2, 3] += height / 1000
        try:
            q, waypoint = solve(target_at_height, orientation, q)
        except RuntimeError:
            return "lift IK failure", None
        if reason := pose_rejection(waypoint, open_hand=False):
            return f"lift {reason}", None
        if c["self_collision"](waypoint["joints"], values):
            return "lift self-collision", None
        if c["table_clearance"](waypoint["joints"], values) <= 0:
            return "lift table collision", None
        lift.append(waypoint)
    return None, lift


def plan_preload_control():
    """Use the unchanged reference pose to isolate target interference."""
    candidates = []
    reference_targets = np.array(plan["close_values_rad"])
    for pinky, ring, middle, yaw in product((0., .025, .050), repeat=4):
        increment = [pinky, ring, middle, 0., 0., yaw]
        values = (reference_targets + increment).tolist()
        static = gaps(measured, values)
        preload = [static[name][0] for name in ("pinky", "ring", "middle", "thumb")]
        if not all(-proxy_limit_mm <= value <= -1 for value in preload):
            continue
        candidates.append((-max(preload), -sum(preload), values))
    for _, _, values in sorted(candidates, reverse=True):
        closure = [list(alpha * np.array(values)) for alpha in np.linspace(0, 1, 31)]
        deepest = min(item[0] for state in closure for item in gaps(measured, state).values())
        states = [(plan["approach"]["joints"], state) for state in closure]
        states += [(entry["joints"], values) for entry in plan["lift_samples"]]
        if deepest < -proxy_limit_mm or any(c["self_collision"](joints, state)
                                               for joints, state in states):
            continue
        if any(c["table_clearance"](joints, state) <= 0 for joints, state in states):
            continue
        screen = {"case": "preload-control", "targets_rad": values,
                  "deepest_fixed_pose_overlap_mm": -deepest,
                  "family": "original pose and three fingers", "proposals": len(candidates)}
        updated = dict(plan, close_values_rad=values, qualification=screen,
                       close_ramp_steps=math.ceil(800 * max(values)))
        destination = root / screen["case"]
        destination.mkdir()
        for name, payload in (("plan.json", updated), ("short.json", route)):
            (destination / name).write_text(json.dumps(payload, indent=2) + "\n")
        print(json.dumps(screen), flush=True)
        return
    raise SystemExit("No screened higher-preload target at the reference pose")


if sys.argv[1:] == ["--preload-control"]:
    plan_preload_control()
    sys.exit(0)
balanced_search = sys.argv[1:] == ["--balanced-contact"]
if sys.argv[1:] and not balanced_search:
    raise SystemExit("Run with no arguments, --preload-control or --balanced-contact")


for offset, rotation in product(offsets, rotations):
    axis, angle = rotation
    target = ref.copy()
    target[:3, 3] += ref_fk[:3, :3] @ (np.array(offset) / 1000)
    orientation = ref_fk[:3, :3] @ Rotation.from_euler(axis, angle, degrees=True).as_matrix()
    target[:3, :3] = orientation
    record = {"offset_local_mm": offset, "rotation_axis_deg": rotation}
    poses.append(record)
    try:
        q, approach = solve(target, orientation, start)
    except RuntimeError:
        record["reject"] = "IK convergence"
        rejections[record["reject"]] += 1
        continue
    fk = np.asarray(approach["achieved_base"])
    pose = fk @ pose_bias
    record["pose"] = {key: approach[key] for key in ("e1_mm", "alignment_deg", "upright_deg", "palm_gap_m")}
    record["rotation_error_deg"] = float(Rotation.from_matrix(fk[:3, :3].T @ orientation).magnitude() * 180 / np.pi)
    joint_model = waist["model"]
    margin = np.minimum(q - joint_model.lowerPositionLimit, joint_model.upperPositionLimit - q)
    j = min(arm_left, key=lambda index: margin[index])
    record["minimum_arm_joint_margin"] = {"joint": names[j], "rad": float(margin[j])}
    if reason := pose_rejection(approach):
        record["reject"] = reason
        rejections[reason] += 1
        continue

    proposals = list(candidate_options(pose))
    record["contact_proposals"] = len(proposals)
    if not proposals:
        rejections["insufficient opposed side witnesses"] += 1
        continue
    # Retain distinct finger groups per pose and both less and more flexed
    # thumb options so the physics sample can distinguish the mechanisms.
    best = {}
    for proposal in proposals:
        score, group, values, _, _ = proposal
        key = (group, values[4] >= .40)
        if key not in best or score > best[key][0]:
            best[key] = proposal
    for (score, group, values, points, span) in best.values():
        pool.append((score, group, values, points, span, record, target, orientation, approach, pose))

if balanced_search:
    # This complementary sample ranks geometry by the minimum normal force
    # for a statically balanced wrench. Favor close contact heights and
    # nearly opposite radial directions in the bounded LP shortlist.
    def shortlist_cost(proposal):
        _, _, _, points, span, *_ = proposal
        return span - .015 * np.mean([-float(point[3] @ points[0][3]) for point in points[1:]])

    tested = []
    required_for_capacity = []
    for proposal in sorted(pool, key=shortlist_cost)[:320]:
        required = required_normal(proposal[3])
        if required is not None:
            required_for_capacity.append((required, proposal))
    old = json.loads((root / "screen.json").read_text())
    stop = "no improvement in balanced wrench geometry within budget"
    for required, proposal in sorted(required_for_capacity, key=lambda item: item[0])[:40]:
        if required >= min(item["ideal_min_normal_N_mu_1_5"] for item in old["selected"]):
            break
        score, group, values, points, span, record, target, orientation, approach, pose = proposal
        summary = {"case": "balanced-contact", "pose": record, "targets_rad": values,
                   "ideal_min_normal_N_mu_1_5": required, "digits": group,
                   "contact_height_span_mm": float(span * 1000)}
        reason, lift = try_candidate(summary, values, pose, target, orientation, approach)
        tested.append(dict(summary, rejection=reason))
        if reason:
            continue
        updated = dict(plan, approach=approach, lift_samples=lift, lift=lift[-1],
                       close_values_rad=values, close_ramp_steps=math.ceil(800 * max(values)),
                       qualification=summary)
        destination = root / summary["case"]
        destination.mkdir()
        for name, payload in (("plan.json", updated), ("short.json", route)):
            (destination / name).write_text(json.dumps(payload, indent=2) + "\n")
        stop = "selected"
        print(json.dumps(summary), flush=True)
        break
    (root / "balanced-screen.json").write_text(json.dumps({
        "linear_program_budget": 320, "closure_sweep_budget": 40,
        "feasible_wrenches": len(required_for_capacity),
        "sweeps": tested, "outcome": stop}, indent=2) + "\n")
    print(stop, flush=True)
    sys.exit(0)


# Cap expensive closure/lift sweeps and select a small diverse simulation set.
selected = []
sweeps = []
families = {}
for score, group, values, points, span, record, target, orientation, approach, pose in sorted(
    pool, key=lambda proposal: proposal[0], reverse=True
):
    axis, angle = record["rotation_axis_deg"]
    family = ("index" in group, angle > 0, angle < 0)
    if families.get(family, 0) >= 1:
        continue
    if len(sweeps) == 96 or len(selected) == 5:
        break
    sweep = {"pose": record, "targets_rad": values, "digits": group, "proxy_score": score,
             "contact_height_span_mm": float(span * 1000)}
    sweeps.append(sweep)
    required = required_normal(points)
    if required is None:
        sweep["rejected"] = "static wrench geometry"
        continue
    sweep["ideal_min_normal_N_mu_1_5"] = required
    reason, lift = try_candidate(sweep, values, pose, target, orientation, approach)
    if reason:
        sweep["rejected"] = reason
        continue

    case = f"candidate-{len(selected) + 1:02}"
    selected.append(dict(sweep, case=case, orientation_family=family))
    families[family] = 1
    destination = root / case
    destination.mkdir(exist_ok=True)
    if (destination / "trial.log").exists():
        raise RuntimeError(f"Existing trial evidence in {destination}")
    updated = dict(plan, approach=approach, lift_samples=lift, lift=lift[-1],
                   close_values_rad=values, close_ramp_steps=math.ceil(800 * max(values)),
                   qualification=selected[-1])
    for name, payload in (("plan.json", updated), ("short.json", route)):
        (destination / name).write_text(json.dumps(payload, indent=2) + "\n")
    print(f"{case}: {family}, {values}, ideal normal {required:.3f} N", flush=True)

screen = {"grid_size": len(poses), "pose_rejections": dict(rejections), "shortlisted": len(pool),
          "sweep_budget": 96, "fixed_bottle_proxy_overlap_cap_mm": proxy_limit_mm,
          "poses": poses, "sweeps": sweeps, "selected": selected}
(root / "screen.json").write_text(json.dumps(screen, indent=2) + "\n")
print(json.dumps({"poses": len(poses), "pool": len(pool), "sweeps": len(sweeps),
                  "selected": len(selected), "pose_rejections": rejections}), flush=True)
