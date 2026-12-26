"""Compare grasp load and contact geometry using the last 40 close ticks."""
import csv
import json
import math
from pathlib import Path
from statistics import mean
import sys

stage = Path(__file__).resolve().parent


def span(values):
    return {"minimum": min(values), "mean": mean(values), "maximum": max(values)}


def norm(vector):
    return math.sqrt(sum(v * v for v in vector))


def summarize(directory):
    with (directory / "grasp-lift.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    with (directory / "trial.jsonl").open() as trace:
        events = [event for line in trace if (event := json.loads(line))["type"].startswith(
            ("step3_", "step3c_audit", "geometry_effort"))]
    close = [row for row in rows if row["phase"] == "close"]
    result = {"phases": list(dict.fromkeys(row["phase"] for row in rows)),
              "close_samples": len(close), "events": events}
    if not close:
        return result
    result["close_peak"] = {field: max(float(row[field]) for row in close) for field in
                           ("load_bound_N", "hand_N", "penetration_mm", "bottle_drift_mm",
                            "bottle_tip_deg", "wrist_N", "unintended_N")}
    assert close[-1]["step"] == str(len(close) - 1)
    aborted = events[-1]["type"] == "step3_abort"

    audit = next(e for e in events if e["type"] == "step3c_audit")
    window = close[-40:]
    paths = list(json.loads(window[-1]["finger_forces_N"]))
    target = [json.loads(window[-1]["finger_target_rad"])[name] for name in audit["channels"]]
    signed = []
    vertical = []
    normal = []
    opposition = []
    axial_span = []
    nz_values = []
    bound_error = []
    by_digit = {digit: [] for digit in ("thumb", "index", "middle", "ring", "pinky")}
    for row in window:
        patch_rows = json.loads(row["patches"])
        patches = [p for p in patch_rows if abs(p["normal_force_N"]) > 1e-6]
        friction_z = sum(p["vector_N"][2] for p in json.loads(row["friction_patches"]))
        vertical.append(sum(p["normal_force_world_N"][2] for p in patches) + friction_z)
        side = [math.sqrt(max(0, 1 - p["normal_world"][2] ** 2)) for p in patches]
        signed.append(sum(max(0, p["normal_force_world_N"][2] + abs(p["normal_force_N"]) * s)
                          for p, s in zip(patches, side)))
        normal.append(sum(abs(p["normal_force_N"]) for p in patches))
        estimate = sum(abs(p["normal_force_N"]) * (abs(p["normal_world"][2]) + 1.5 * s)
                       for p, s in zip(patches, side))
        bound_error.append(abs(estimate - float(row["load_bound_N"])))
        forces = json.loads(row["finger_forces_N"])
        for digit, values in by_digit.items():
            values.append(sum(force for name, force in forces.items()
                              if name.split("/")[-1].startswith(f"L_{digit}_")))
        nz_values.extend(abs(p["normal_world"][2]) for p in patches)
        thumb = [p for p in patches if "/L_thumb_" in paths[p["filter_index"]]]
        fingers = [p for p in patches if p not in thumb]
        if thumb and fingers:
            for a in thumb:
                for b in fingers:
                    opposition.append(sum(x * y for x, y in zip(a["normal_world"], b["normal_world"])))
                    axial_span.append(abs(a["world_m"][2] - b["world_m"][2]) * 1000)
    result["last_before_abort" if aborted else "settled"] = {
        "joint_targets_rad": dict(zip(audit["channels"], target)),
        "joint_measured_rad": json.loads(window[-1]["finger_rad"]),
        "opposing_ticks": sum(row["opposing"] == "True" for row in window),
        "max_abs_normal_z": max(nz_values, default=0.0),
        "normal_force_sum_N": span(normal), "vertical_contact_N": span(vertical),
        "directional_bound_mu_1_N": span(signed),
        "original_bound_N": span([float(row["load_bound_N"]) for row in window]),
        "formula_max_abs_error_N": max(bound_error),
        "thumb_opposing_normal_dot": span(opposition) if opposition else None,
        "thumb_opposing_height_difference_mm": span(axial_span) if axial_span else None,
        "digit_peak_normal_N": {digit: max(values) for digit, values in by_digit.items()},
    }
    capture = directory / "contact-audit.jsonl"
    if capture.exists():
        with capture.open() as stream:
            captures = [json.loads(line) for line in stream]
        points = [row for row in rows if float(row["hand_N"]) > 0]
        assert len(captures) == len(points)
        window_steps = {row["step"] for row in window}
        last = [(capture, row) for capture, row in zip(captures, points)
                if row["phase"] == "close" and row["step"] in window_steps]
        if not last:
            return result
        assert last[0][0]["filter_paths"] == paths[:-1]
        diffs = []
        residuals = []
        independent_bounds = []
        for capture, row in last:
            patches = json.loads(row["patches"])
            by_partner = [[0.0] * 3 for _ in capture["matrix_N"]]
            for patch in patches:
                for axis, value in enumerate(patch["normal_force_world_N"]):
                    by_partner[patch["filter_index"]][axis] += value
            diffs.append(sum(norm([a - b for a, b in zip(matrix, patch)])
                             for matrix, patch in zip(capture["matrix_N"], by_partner)))
            residuals.append(capture["bottle_net_normal_N"][2] -
                             sum(v[2] for v in capture["matrix_N"]))
            upper = sum(abs(v[2]) + 1.5 * math.hypot(v[0], v[1]) for v in capture["matrix_N"])
            independent_bounds.append(upper)
        result["force_matrix_audit"] = {"captured_ticks": len(last),
            "max_reported_points": max(c["reported_points"] for c, _ in last),
            "patch_vs_matrix_vector_error_N": span(diffs),
            "bottle_net_minus_hand_normal_z_N": span(residuals),
            "partner_resultant_bound_mu_1_5_N": span(independent_bounds),
        }
    return result


result = {"baseline": summarize(stage.parent / "step3f-leverage")}
for case in sys.argv[1:]:
    result[case] = summarize(stage.with_name(f"{stage.name}-{case}"))
(stage / "comparison.json").write_text(json.dumps(result, indent=2) + "\n")
