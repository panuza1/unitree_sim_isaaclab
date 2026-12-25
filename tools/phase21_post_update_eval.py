#!/usr/bin/env python3
"""One bounded, physics-based scripted pick/place using IsaacLab's native G1 Inspire Pink-IK task."""
from __future__ import annotations

# IsaacLab's own Pink IK test imports this pinned module before starting Kit.
import pinocchio  # noqa: F401

import json
import math
from pathlib import Path
import time

from isaaclab.app import AppLauncher

OUT = Path(__file__).resolve().parents[1] / "results/post_update/phase21"
OUT.mkdir(parents=True, exist_ok=True)
app = AppLauncher(headless=True, enable_cameras=True, device="cuda:0").app
env = None
writer = None


def main() -> None:
    import cv2
    import numpy as np
    import torch
    import isaaclab.sim as sim_utils
    import gymnasium as gym
    import isaaclab_tasks  # noqa: F401
    import isaaclab_tasks.manager_based.manipulation.pick_place  # noqa: F401
    from isaaclab.assets import RigidObjectCfg
    from isaaclab.managers import SceneEntityCfg
    from isaaclab.sensors import Camera, CameraCfg
    from isaaclab.sim.schemas.schemas_cfg import MassPropertiesCfg
    from isaaclab.utils.math import quat_mul
    from isaaclab_tasks.utils import parse_env_cfg

    global env, writer
    task = "Isaac-PickPlace-G1-InspireFTP-Abs-v0"
    cfg = parse_env_cfg(task, device="cuda:0", num_envs=1)
    print("SCRIPT: parsed native G1 Inspire pick/place config", flush=True)
    cfg.episode_length_s = 60.0
    cfg.events.reset_object.params["pose_range"] = {"x": [0.0, 0.0], "y": [0.0, 0.0]}
    # Replace the task's demonstration wheel with a stable, hand-sized cylinder. The
    # Unitree/IsaacLab robot, table, Pink IK action and finger controller remain upstream.
    cfg.scene.object = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/Object",
        # Keep the test object on the front, open portion of the packing table,
        # inside the left arm's empirically reachable workspace.
        init_state=RigidObjectCfg.InitialStateCfg(pos=(-0.25, 0.50, 1.164), rot=(1.0, 0.0, 0.0, 0.0)),
        spawn=sim_utils.CylinderCfg(
            radius=0.06,
            height=0.34,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=False, retain_accelerations=False),
            mass_props=MassPropertiesCfg(mass=0.12),
            collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True, contact_offset=0.005,
                                                               rest_offset=0.0),
            physics_material=sim_utils.RigidBodyMaterialCfg(static_friction=1.2, dynamic_friction=1.0,
                                                             restitution=0.0),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.85, 0.12, 0.08)),
        ),
    )
    print("SCRIPT: creating scene", flush=True)
    env = gym.make(task, cfg=cfg).unwrapped
    print("SCRIPT: scene created", flush=True)
    env.reset()
    print("SCRIPT: reset complete", flush=True)
    robot = env.scene["robot"]
    obj = env.scene["object"]
    action_term = env.action_manager.get_term("pink_ik_cfg")
    print("SCRIPT: Pink IK action term ready", flush=True)
    li = robot.data.body_names.index("left_wrist_yaw_link")
    ri = robot.data.body_names.index("right_wrist_yaw_link")
    hand_ids = action_term._hand_joint_ids
    hand_names = action_term._hand_joint_names
    assert env.action_manager.total_action_dim == 38
    assert len(hand_ids) == len(hand_names) == 24

    camera = Camera(CameraCfg(
        prim_path="/World/ScriptedOverview", width=960, height=720, data_types=["rgb"],
        spawn=sim_utils.PinholeCameraCfg(focal_length=24.0), update_period=0.0,
    ))
    print("SCRIPT: camera created", flush=True)
    env.sim.reset()
    camera.set_world_poses_from_view(
        torch.tensor([[0.95, -0.90, 1.75]], device=env.device),
        torch.tensor([[0.18, 0.36, 1.02]], device=env.device),
    )
    writer = cv2.VideoWriter(str(OUT / "scripted_pick_place.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 20,
                             (camera.cfg.width, camera.cfg.height))
    print("SCRIPT: camera ready; starting motion", flush=True)
    assert writer.isOpened()

    initial_left = robot.data.body_pos_w[0, li].clone()
    initial_right = robot.data.body_pos_w[0, ri].clone()
    left_quat = robot.data.body_quat_w[0, li].clone()
    right_quat = robot.data.body_quat_w[0, ri].clone()
    print("SCRIPT: captured wrist initial state", flush=True)
    # Let the cylinder settle under gravity before defining the grasp-height datum.
    neutral = torch.zeros((1, 38), device=env.device)
    neutral[0, 0:3], neutral[0, 3:7] = initial_left, left_quat
    neutral[0, 7:10], neutral[0, 10:14] = initial_right, right_quat
    neutral[0, 14:38] = robot.data.joint_pos[0, hand_ids]
    for _ in range(30):
        env.step(neutral)
    initial_obj = obj.data.root_pos_w[0].clone()
    initial_left = robot.data.body_pos_w[0, li].clone()
    initial_right = robot.data.body_pos_w[0, ri].clone()
    left_quat = robot.data.body_quat_w[0, li].clone()
    right_quat = robot.data.body_quat_w[0, ri].clone()
    print("SCRIPT: cylinder settled; refreshed object and wrist reference", flush=True)
    # Use the left arm for this workspace trial. Keep the other wrist at its
    # settled pose and reuse the measured finger-to-wrist offset from the
    # right-arm trace.
    active_i = li
    active_initial, inactive_initial = initial_left, initial_right
    active_quat, inactive_quat = left_quat, right_quat
    # Approach above the cylinder, close with the native Inspire joint
    # controller, and verify a stable lift before any transport or placement.
    # The last trace placed finger-link centers near z=1.28 m, 6 mm above the
    # 28 cm cylinder top. Keep the same reachable wrist pose and tabletop base,
    # and raise the cylinder top by 6 cm into the measured finger band.
    grasp_bias = torch.tensor([-0.02, -0.10, 0.056], device=env.device)
    pick = initial_obj + grasp_bias
    # The prior trace showed contact during reach_above: the measured fingers
    # extend below the wrist target, so keep their full vertical sweep above
    # the cylinder until horizontal alignment is complete.
    approach = pick + torch.tensor([0.0, 0.0, 0.28], device=env.device)
    clear_z = pick[2] + 0.40
    rise = active_initial.clone()
    rise[2] = clear_z
    over_object = pick.clone()
    over_object[2] = clear_z
    close_height = pick.clone()
    place_xy = torch.tensor([0.29, 0.50], device=env.device)
    lift = pick + torch.tensor([0.0, 0.0, 0.16], device=env.device)
    carry = torch.tensor([place_xy[0].item() - 0.03, place_xy[1].item() - 0.10,
                          initial_obj[2].item() + 0.14], device=env.device)
    place = torch.tensor([place_xy[0].item() - 0.03, place_xy[1].item() - 0.10,
                          initial_obj[2].item()], device=env.device)
    # World-Y quarter-turn points fingers forward; world-X -30° pitches them
    # down while keeping the wrist above the tabletop.
    wrist_down_quat = quat_mul(
        torch.tensor([math.cos(math.pi / 12), -math.sin(math.pi / 12), 0.0, 0.0], device=env.device),
        quat_mul(torch.tensor([2**-0.5, 0.0, 2**-0.5, 0.0], device=env.device), active_quat),
    )

    open_hand = robot.data.joint_pos[0, hand_ids].clone()
    close_hand = open_hand.clone()
    for j, name in enumerate(hand_names):
        # Use the simulator's named proximal/intermediate Inspire joints and
        # source-defined hard limits. Values are bounded within those limits.
        if "proximal_yaw" in name:
            close_hand[j] = 1.10
        elif "thumb_proximal_pitch" in name:
            close_hand[j] = 0.55
        elif "thumb_intermediate" in name:
            close_hand[j] = 0.75
        elif "thumb_distal" in name:
            close_hand[j] = 1.10
        elif "intermediate" in name:
            close_hand[j] = 1.60
        elif "proximal" in name:
            close_hand[j] = 1.60
    print("SCRIPT: prepared bounded hand targets", flush=True)
    limits = robot.data.joint_pos_limits[0].cpu().numpy()
    hand_limits = limits[np.asarray(hand_ids, dtype=np.int64)]
    # Bound close targets against the live articulation limits with 5% margin.
    close_hand = torch.minimum(torch.maximum(close_hand, torch.as_tensor(
        hand_limits[:, 0], device=env.device)), torch.as_tensor(
        hand_limits[:, 1] - 0.05 * (hand_limits[:, 1] - hand_limits[:, 0]), device=env.device))
    assert np.all(close_hand.cpu().numpy() >= hand_limits[:, 0])
    assert np.all(close_hand.cpu().numpy() <= hand_limits[:, 1])

    records: list[dict] = []
    contact_samples: list[float] = []
    frames = 0
    step_count = 0

    def make_action(active_pos: torch.Tensor, hand_pos: torch.Tensor) -> torch.Tensor:
        a = torch.zeros((1, 38), device=env.device)
        a[0, 0:3] = active_pos
        a[0, 3:7] = wrist_down_quat
        a[0, 7:10] = inactive_initial
        a[0, 10:14] = inactive_quat
        a[0, 14:38] = hand_pos
        return a

    def one_step(label: str, target: torch.Tensor, hand_pos: torch.Tensor) -> None:
        nonlocal frames, step_count
        if step_count == 0:
            print("SCRIPT: entering first native Pink-IK env.step", flush=True)
        _, _, terminated, truncated, _ = env.step(make_action(target, hand_pos))
        step_count += 1
        if step_count == 1:
            print("SCRIPT: first env.step returned", flush=True)
        wrist = robot.data.body_pos_w[0, active_i]
        obj_pos = obj.data.root_pos_w[0]
        err = torch.linalg.vector_norm(wrist - target)
        positions = robot.data.joint_pos[0].cpu().numpy()
        violation = np.maximum(limits[:, 0] - positions, positions - limits[:, 1])
        # Object displacement while the hand is closed is the contact evidence;
        # no object pose or attachment is written by this script.
        fmag = float(torch.linalg.vector_norm(obj.data.root_vel_w[0]).item())
        contact_samples.append(fmag)
        rec = {"step": step_count, "phase": label, "wrist_target": target.cpu().tolist(),
                        "wrist_position": wrist.cpu().tolist(), "wrist_error_m": float(err.item()),
                        "hand_target_max_rad": float(hand_pos.max().item()),
                        "hand_position_max_rad": float(robot.data.joint_pos[0, hand_ids].max().item()),
                        "hand_target_error_max_rad": float(torch.max(torch.abs(
                            robot.data.joint_pos[0, hand_ids] - hand_pos)).item()),
                        "object_position": obj_pos.cpu().tolist(), "object_velocity": obj.data.root_vel_w[0].cpu().tolist(),
                        "object_speed_m_s": fmag,
                        "joint_limit_overshoot_rad": float(max(0.0, float(violation.max()))),
                        "terminated": bool(terminated.any().item()), "truncated": bool(truncated.any().item())}
        if label in ("reach_above", "approach_over_object", "pregrasp_lower", "reach_to_object", "grasp_close") and len(records) % 5 == 0:
            body_pos = robot.data.body_pos_w[0]
            distances = torch.linalg.vector_norm(body_pos - obj_pos[None, :], dim=1)
            finger_idxs = [i for i, n in enumerate(robot.data.body_names)
                           if any(part in n.lower() for part in ("index", "middle", "ring", "pinky", "thumb"))]
            nearest = sorted(finger_idxs, key=lambda i: distances[i].item())[:6]
            rec["nearest_finger_links_to_object"] = [
                {"body": robot.data.body_names[i], "distance_m": float(distances[i].item()),
                 "position": body_pos[i].cpu().tolist()} for i in nearest]
        records.append(rec)
        if step_count == 1:
            print("SCRIPT: updating first overview frame", flush=True)
        camera.update(1.0 / 20.0, force_recompute=True)
        rgb = camera.data.output["rgb"][0, ..., :3].cpu().numpy()
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        cv2.putText(bgr, label, (16, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 2)
        writer.write(bgr)
        frames += 1
        if step_count == 1:
            print("SCRIPT: first overview frame written", flush=True)

    def move(label: str, start: torch.Tensor, end: torch.Tensor, hand: torch.Tensor, n: int = 30) -> None:
        for k in range(1, n + 1):
            t = k / n
            # smoothstep position profile; Pink IK remains the native controller.
            s = t * t * (3 - 2 * t)
            one_step(label, start.lerp(end, s), hand)

    start_wall = time.perf_counter()
    print("SCRIPT: beginning settle loop", flush=True)
    # Settle first and capture a baseline frame.
    for _ in range(10):
        one_step("settle", active_initial, open_hand)
    # Raise first, then translate over the object at 22 cm above the pick pose.
    # The prior trace showed the arm's diagonal approach pushed the object
    # before the hand reached the recorded grasp point.
    move("clearance_rise", active_initial, rise, open_hand, n=30)
    move("reach_above", rise, over_object, open_hand, n=35)
    move("approach_over_object", over_object, approach, open_hand, n=25)
    # Reach the measured finger-to-object alignment while still open. The
    # previous trace showed closure 8 cm above the object pushed it sideways;
    # close only after the open hand has arrived at the grasp pose.
    move("pregrasp_lower", approach, close_height, open_hand, n=30)
    for k in range(40):
        t = (k + 1) / 40
        s = t * t * (3 - 2 * t)
        one_step("grasp_close", close_height, open_hand.lerp(close_hand, s))
    move("lift", pick, lift, close_hand, n=35)
    for _ in range(20):
        one_step("hold_lift", lift, close_hand)

    hold_rows = [r for r in records if r["phase"] == "hold_lift"]
    hold_obj = np.asarray([r["object_position"] for r in hold_rows])
    hold_wrist = np.asarray([r["wrist_position"] for r in hold_rows])
    expected_rel = (initial_obj - pick).cpu().numpy()
    hold_rel_error = np.linalg.norm((hold_obj[-10:] - hold_wrist[-10:]) - expected_rel[None, :], axis=1)
    grasp_lift_pass = bool(hold_obj[:, 2].max() - initial_obj[2].item() >= 0.06
                           and hold_rel_error.max() <= 0.05)
    if grasp_lift_pass:
        move("transport", lift, carry, close_hand, n=35)
        move("lower_to_place", carry, place, close_hand, n=25)
        for _ in range(20):
            one_step("release", place, open_hand)
        move("retract", place, active_initial, open_hand, n=25)
        for _ in range(30):
            one_step("settle_at_goal", active_initial, open_hand)

    arr_obj = np.asarray([r["object_position"] for r in records], dtype=np.float64)
    by_phase: dict[str, list[dict]] = {}
    for r in records:
        by_phase.setdefault(r["phase"], []).append(r)
    phase_metrics = {}
    for name, rows in by_phase.items():
        errs = np.asarray([r["wrist_error_m"] for r in rows])
        phase_metrics[name] = {"samples": len(rows), "wrist_mae_m": float(errs.mean()),
                               "wrist_rmse_m": float(np.sqrt((errs**2).mean())),
                               "wrist_max_error_m": float(errs.max())}
    max_lift = float(arr_obj[:, 2].max() - initial_obj[2].item())
    final = arr_obj[-1]
    goal_xy_error = float(np.linalg.norm(final[:2] - place_xy.cpu().numpy())) if grasp_lift_pass else None
    goal_height_error = float(final[2] - initial_obj[2].item())
    contact_peak = max(contact_samples, default=0.0)
    limits_all = np.asarray([r["joint_limit_overshoot_rad"] for r in records])
    result = {
        "status": "PASS" if (grasp_lift_pass and goal_xy_error is not None and goal_xy_error <= 0.12
                              and abs(goal_height_error) <= 0.10
                              and limits_all.max() <= 1e-3) else "PARTIAL",
        "kind": "scripted_simulation_baseline_not_VLA",
        "task": task,
        "physics_dt_s": float(env.sim.get_physics_dt()), "control_dt_s": float(env.step_dt),
        "physics_steps": step_count * int(round(env.step_dt / env.sim.get_physics_dt())),
        "control_steps": step_count, "video_frames": frames,
        "wall_time_s": time.perf_counter() - start_wall,
        "initial_object_position": initial_obj.cpu().tolist(), "final_object_position": final.tolist(),
        "goal_xy": place_xy.cpu().tolist(), "goal_xy_error_m": goal_xy_error,
        "object_max_lift_m": max_lift, "released_object_height_delta_m": goal_height_error,
        "grasp_lift_status": "PASS" if grasp_lift_pass else "PARTIAL",
        "grasp_hold_relative_error_max_m_last_10_steps": float(hold_rel_error.max()),
        "placement_attempted": grasp_lift_pass,
        "object_speed_peak_m_s": contact_peak,
        "object_speed_peak_is_contact_quality_evidence": False,
        "moving_object_steps_over_0_05m_s": int((np.asarray(contact_samples) > 0.05).sum()),
        "joint_limit_overshoot_max_rad": float(limits_all.max()),
        "joint_limit_violating_steps_over_0_001_rad": int((limits_all > 1e-3).sum()),
        "tracking_by_phase": phase_metrics,
        "collision_scope": "physical object trajectory/velocity and joint-limit monitoring; per-pair collision forces are not instrumented",
        "artificial_attachment_or_object_pose_write": False,
        "policy_inference": False,
        "failure_reasons": (["object was not lifted by at least 0.06 m"] if max_lift < 0.06 else [])
                            + (["object did not remain within 0.05 m of its grasp-relative pose"]
                               if hold_rel_error.max() > 0.05 else [])
                            + (["final object is farther than 0.12 m from placement goal"]
                               if goal_xy_error is not None and goal_xy_error > 0.12 else []),
    }
    (OUT / "results.json").write_text(json.dumps(result, indent=2) + "\n")
    (OUT / "trace.jsonl").write_text("".join(json.dumps(r) + "\n" for r in records))
    print("SCRIPTED_BASELINE_RESULT", json.dumps(result, sort_keys=True), flush=True)


failure = None
try:
    main()
except BaseException as exc:
    import traceback
    error = traceback.format_exc()
    (OUT / "error.txt").write_text(error)
    print(error, flush=True)
    failure = exc
finally:
    if writer is not None:
        writer.release()
    if env is not None:
        env.close()
    app.close()
if failure is not None:
    raise SystemExit(1)
