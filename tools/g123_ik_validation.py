"""Compare the simulated palms and actual named joint state against upstream FK."""
import math

import torch
from isaaclab.utils.math import matrix_from_quat
from pxr import Usd, UsdGeom

from tools.g123_ik_bridge import G123IkBridge

SIDES = ("left", "right")
JOINTS = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll")
FIXTURES = (
    (0.0, 0.0, 0.0, 0.0, 0.0),
    (-0.25, 0.15, 0.12, 0.55, -0.20),
    (0.18, -0.22, -0.16, 0.92, 0.35),
)


def verified_rotation(quaternion):
    """Interpret the active IsaacLab quaternion as XYZW and return a matrix."""
    if not bool(torch.isfinite(quaternion).all()) or not torch.allclose(
        quaternion.norm(dim=-1), torch.ones_like(quaternion[..., 0]), atol=1e-4, rtol=0
    ):
        raise ValueError("Invalid XYZW quaternion")
    return matrix_from_quat(quaternion)


def pose(pos, quat):
    output = torch.eye(4, device=pos.device, dtype=pos.dtype)
    output[:3, :3] = verified_rotation(quat)
    output[:3, 3] = pos
    return output


def palm_mounts(stage, device):
    root = stage.GetPrimAtPath("/World/Robot")
    cache = UsdGeom.XformCache()
    mounts = {}
    for side in SIDES:
        wrist = next(p for p in Usd.PrimRange(root) if p.GetName() == f"{side}_wrist_roll_rubber_hand")
        palm = wrist.GetChild(f"{side[0].upper()}_hand_base_link")
        relative = cache.GetLocalToWorldTransform(palm) * cache.GetLocalToWorldTransform(wrist).GetInverse()
        mounts[side] = torch.tensor([[relative[j][i] for j in range(4)] for i in range(4)],
                                    device=device, dtype=torch.float32)
    return mounts


def sim_palms(robot, mounts):
    data = robot.data
    pos, quat = data.body_link_pos_w.torch[0], data.body_link_quat_w.torch[0]
    base_index = data.body_names.index("pelvis")
    base_inverse = torch.linalg.inv(pose(pos[base_index], quat[base_index]))
    output = {}
    for side in SIDES:
        index = data.body_names.index(f"{side}_wrist_roll_rubber_hand")
        output[side] = base_inverse @ pose(pos[index], quat[index]) @ mounts[side]
    return output


def errors(actual, reference):
    position = float((actual[:3, 3] - reference[:3, 3]).norm())
    relative = actual[:3, :3].mT @ reference[:3, :3]
    rotation = math.degrees(math.acos(float(((relative.trace() - 1) / 2).clamp(-1, 1))))
    return position, rotation


def validate(robot, stage, nominal, record):
    names = list(robot.data.joint_names)
    expected = [f"{side}_{joint}_joint" for side in SIDES for joint in JOINTS]
    identity = nominal.new_tensor([0, 0, 0, 1])
    half = math.sqrt(0.5)
    yaw = nominal.new_tensor([0, 0, half, half])
    assert torch.allclose(verified_rotation(identity), torch.eye(3, device=nominal.device))
    assert torch.allclose(verified_rotation(yaw) @ nominal.new_tensor([1, 0, 0]),
                          nominal.new_tensor([0, 1, 0]), atol=1e-6)
    mounts = palm_mounts(stage, nominal.device)
    record(type="frame_setup", convention="XYZW", base="pelvis",
           mount_matrices={s: t.tolist() for s, t in mounts.items()})
    issues = []
    with G123IkBridge(record) as bridge:
        assert set(bridge.names) == set(expected)
        for case, fixture in enumerate(FIXTURES):
            target = nominal.clone()
            for side, sign in zip(SIDES, (1, -1)):
                for joint, value in zip(JOINTS, fixture):
                    target[0, names.index(f"{side}_{joint}_joint")] = value * (
                        sign if joint in ("shoulder_roll", "shoulder_yaw", "wrist_roll") else 1
                    )
            limits = robot.data.joint_pos_limits.torch[0]
            assert bool(((target[0] >= limits[:, 0]) & (target[0] <= limits[:, 1])).all())
            robot.write_joint_state_to_sim_index(position=target, velocity=torch.zeros_like(target))
            actual = robot.data.joint_pos.torch[0]
            state = {name: float(actual[names.index(name)]) for name in expected}
            reply = bridge.call("fk", joints_rad=state)
            if state != reply["joints_rad"]:
                raise RuntimeError("Named joint state failed exact round trip")
            palms = sim_palms(robot, mounts)
            for side in SIDES:
                pos_error, rot_error = errors(palms[side], nominal.new_tensor(reply["palms"][side]))
                record(type="frame_check", case=case, side=side, position_error_m=pos_error,
                       rotation_error_deg=rot_error, simulated_palm=palms[side].tolist())
                if pos_error > 0.002 or rot_error > 1.0:
                    issues.append((case, side, pos_error, rot_error))
        if issues:
            raise RuntimeError(f"Simulated palm FK disagrees with upstream: {issues}")
        bridge.call("solve", joints_rad=state, palms=reply["palms"])
    robot.write_joint_state_to_sim_index(position=nominal, velocity=torch.zeros_like(nominal))
    print("G123_FRAME_PASS cases=3 palms=2 named_joints=10")


def track(robot, sim, stage, nominal, record, capture=None, hold_s=2.0, gravity_source="none"):
    """Run predeclared reachable targets under position drives with contact monitoring."""
    import warp as wp
    from pxr import UsdPhysics

    fixtures = (
        (-0.30, 0.13, 0.08, 0.46, -0.12),
        (-0.44, 0.20, 0.16, 0.72, 0.18),
        (-0.15, 0.29, -0.16, 0.92, -0.24),
        (0.09, 0.24, 0.15, 1.05, 0.28),
        (0.18, 0.35, -0.18, 0.75, 0.10),
    )
    names = list(robot.data.joint_names)
    limits = robot.data.joint_pos_limits.torch[0]
    mounts = palm_mounts(stage, nominal.device)
    paths = [str(prim.GetPath()) for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/Robot"))
             if prim.HasAPI(UsdPhysics.RigidBodyAPI)]
    from isaaclab.sim import SimulationContext
    contact_view = SimulationContext.instance().physics_sim_view.create_rigid_contact_view(paths)
    dt = sim.get_physics_dt()
    clock = 0

    def sample():
        joints = robot.data.joint_pos.torch[0]
        over = (torch.maximum(limits[:, 0] - joints, joints - limits[:, 1])).max()
        forces = contact_view.get_net_contact_forces(dt=dt)
        if not isinstance(forces, torch.Tensor):
            forces = wp.to_torch(forces)
        force = float(forces.norm(dim=-1).max())
        if not bool(torch.isfinite(joints).all()) or float(over) > 0.001 or force > 1e-5:
            raise RuntimeError(f"Tracking gate failed at tick {clock}: overshoot={float(over):g} contact={force:g} N")
        return joints, float(over), force

    with G123IkBridge(record) as bridge:
        indices = {name: names.index(name) for name in bridge.names}

        def joints_by_name(q):
            return {name: float(q[index]) for name, index in indices.items()}

        def advance(target, count, name, desired=None):
            nonlocal clock
            window = []
            for _ in range(count):
                next_frame = capture is not None and clock % 10 == 0
                robot.set_joint_position_target(target)
                gravity_ff = None
                if gravity_source != "none":
                    arm_indices = [indices[joint] for joint in bridge.names]
                    if gravity_source == "isaaclab":
                        gravity_all = robot.data.gravity_compensation_forces.torch[0]
                        gravity_ff = gravity_all[arm_indices]
                    elif gravity_source == "pinocchio":
                        gravity_reply = bridge.call("gravity", joints_rad=joints_by_name(robot.data.joint_pos.torch[0]))
                        gravity_ff = nominal.new_tensor([gravity_reply["gravity_effort_nm"][joint]
                                                         for joint in bridge.names])
                    else:
                        raise ValueError(f"Unknown gravity source: {gravity_source}")
                    robot.actuators.target_command.set_effort_index(
                        value=gravity_ff.unsqueeze(0), joint_ids=arm_indices
                    )
                robot.write_data_to_sim()
                sim.step(render=next_frame)
                robot.update(dt)
                clock += 1
                q, over, force = sample()
                command = target[0]
                target_buffer = robot.data.joint_pos_target.torch[0]
                torque = robot.data.applied_torque.torch[0]
                effort_limit = robot.data.joint_effort_limits.torch[0]
                stiffness = robot.data.joint_stiffness.torch[0]
                damping = robot.data.joint_damping.torch[0]
                if desired is not None or next_frame:
                    palms = sim_palms(robot, mounts)
                if next_frame:
                    data = robot.data
                    base = data.body_names.index("pelvis")
                    base_world = pose(data.body_link_pos_w.torch[0, base], data.body_link_quat_w.torch[0, base])
                    focus = (base_world @ torch.stack(list(palms.values()))[:, :, 3].mT).mT[:, :3].mean(0)
                    capture(focus)
                if desired is not None:
                    residuals = {side: errors(palms[side], desired[side]) for side in SIDES}
                    window.append(residuals)
                    record(type="tracking_step", tick=clock, target=name, position_error_m={s: residuals[s][0] for s in SIDES},
                           orientation_error_deg={s: residuals[s][1] for s in SIDES},
                           limit_overshoot_rad=over, peak_contact_force_N=force,
                           joints_rad=joints_by_name(q),
                           commanded_joints_rad=joints_by_name(command),
                           target_buffer_joints_rad=joints_by_name(target_buffer),
                           target_buffer_error_rad={joint: float(target_buffer[index] - command[index])
                                                    for joint, index in indices.items()},
                           applied_torque_nm={joint: float(torque[index]) for joint, index in indices.items()},
                           effort_limit_nm={joint: float(effort_limit[index]) for joint, index in indices.items()},
                           stiffness_nm_per_rad={joint: float(stiffness[index]) for joint, index in indices.items()},
                           damping_nm_s_per_rad={joint: float(damping[index]) for joint, index in indices.items()},
                           gravity_feedforward_nm=({joint: float(gravity_ff[k])
                                                    for k, joint in enumerate(bridge.names)}
                                                   if gravity_ff is not None else None))
            return window

        advance(nominal, 300, "settle")
        ready = bridge.call("fk", joints_rad=joints_by_name(nominal[0]))["palms"]
        goals = []
        for case, fixture in enumerate(fixtures, start=1):
            seed = nominal.clone()
            for side, sign in zip(SIDES, (1, -1)):
                for joint, value in zip(JOINTS, fixture):
                    seed[0, indices[f"{side}_{joint}_joint"]] = value * (
                        sign if joint in ("shoulder_roll", "shoulder_yaw", "wrist_roll") else 1
                    )
            goal = bridge.call("fk", joints_rad=joints_by_name(seed[0]))["palms"]
            goals.append((f"target_{case}", goal))
        goals.append(("ready", ready))
        record(type="tracking_targets", goals=goals, sample_dt_s=dt, hold_s=hold_s,
               acceptance={"position_m": 0.02, "contact_N": 1e-5})

        for label, goal in goals:
            desired = {side: nominal.new_tensor(t) for side, t in goal.items()}
            if label == "ready":
                # The accepted ready pose is the exact saved nominal joint vector.
                # Returning to it directly avoids asking the 5-DoF solver to match
                # an overconstrained 6D pose on the final reset transition.
                finish = nominal.clone()
                solver_residual = {side: errors(nominal.new_tensor(ready[side]), desired[side])
                                   for side in SIDES}
                start = robot.data.joint_pos.torch.clone()
                for k in range(70):
                    advance(start.lerp(finish, (k + 1) / 70), 1, label)
                advance(finish, int(1.0 / dt), label)
                settled = advance(finish, math.ceil(hold_s / dt), label, desired)
                measured = robot.data.joint_pos.torch[0]
                joint_error = {name: float(measured[index] - finish[0, index]) for name, index in indices.items()}
                torque = robot.data.applied_torque.torch[0]
                effort_limit = robot.data.joint_effort_limits.torch[0]
                stiffness = robot.data.joint_stiffness.torch[0]
                damping = robot.data.joint_damping.torch[0]
                achieved = sim_palms(robot, mounts)
                achieved_error = {side: errors(achieved[side], desired[side]) for side in SIDES}
                peaks = {side: max(row[side][0] for row in settled) for side in SIDES}
                record(type="tracking_gate", target=label, return_method="saved_nominal_joint_position",
                       gravity_source=gravity_source, hold_s=len(settled) * dt,
                       solver_fk_residual_m={side: solver_residual[side][0] for side in SIDES},
                       solver_fk_orientation_residual_deg={side: solver_residual[side][1] for side in SIDES},
                       final_joint_tracking_error_rad=joint_error,
                       final_applied_torque_nm={name: float(torque[index]) for name, index in indices.items()},
                       final_effort_limit_nm={name: float(effort_limit[index]) for name, index in indices.items()},
                       final_stiffness_nm_per_rad={name: float(stiffness[index]) for name, index in indices.items()},
                       final_damping_nm_s_per_rad={name: float(damping[index]) for name, index in indices.items()},
                       achieved_position_error_m={side: achieved_error[side][0] for side in SIDES},
                       achieved_orientation_error_deg={side: achieved_error[side][1] for side in SIDES},
                       position_peaks_m=peaks,
                       orientation_peak_deg={side: max(row[side][1] for row in settled) for side in SIDES})
                if max(peaks.values()) >= 0.02:
                    raise RuntimeError(f"Cartesian tracking failed {label}: {peaks}")
                continue
            # Correct the position seed for the difference between rigid FK and
            # the measured palm under gravity. Keep the original rotation target.
            for correction in range(3):
                current, _, _ = sample()
                named = joints_by_name(current)
                kinematic = bridge.call("fk", joints_rad=named)["palms"]
                actual = sim_palms(robot, mounts)
                adjusted = {side: desired[side].clone() for side in SIDES}
                for side in SIDES:
                    adjusted[side][:3, 3] += nominal.new_tensor(kinematic[side])[:3, 3] - actual[side][:3, 3]
                request = {side: t.tolist() for side, t in adjusted.items()}
                for _ in range(4):
                    solve_reply = bridge.call("solve", joints_rad=named, palms=request)
                    solution = solve_reply["joints_rad"]
                finish = nominal.clone()
                for name, angle in solution.items():
                    i = indices[name]
                    if not float(limits[i, 0]) - 1e-6 <= angle <= float(limits[i, 1]) + 1e-6:
                        raise RuntimeError(f"IK setpoint outside limits for {name}: {angle}")
                    finish[0, i] = angle
                solver_residual = {side: errors(nominal.new_tensor(solve_reply["palms"][side]), adjusted[side])
                                   for side in SIDES}
                start = robot.data.joint_pos.torch.clone()
                for k in range(70):
                    advance(start.lerp(finish, (k + 1) / 70), 1, label)
                advance(finish, int(1.0 / dt), label)
                if max(errors(sim_palms(robot, mounts)[side], desired[side])[0] for side in SIDES) < 0.015:
                    break
            settled = advance(finish, math.ceil(hold_s / dt), label, desired)
            measured = robot.data.joint_pos.torch[0]
            joint_error = {name: float(measured[index] - finish[0, index]) for name, index in indices.items()}
            torque = robot.data.applied_torque.torch[0]
            effort_limit = robot.data.joint_effort_limits.torch[0]
            stiffness = robot.data.joint_stiffness.torch[0]
            damping = robot.data.joint_damping.torch[0]
            achieved = sim_palms(robot, mounts)
            achieved_error = {side: errors(achieved[side], desired[side]) for side in SIDES}
            peaks = {side: max(row[side][0] for row in settled) for side in SIDES}
            record(type="tracking_gate", target=label, hold_s=len(settled) * dt,
                   gravity_source=gravity_source,
                   solver_fk_residual_m={side: solver_residual[side][0] for side in SIDES},
                   solver_fk_orientation_residual_deg={side: solver_residual[side][1] for side in SIDES},
                   final_joint_tracking_error_rad=joint_error,
                   final_applied_torque_nm={name: float(torque[index]) for name, index in indices.items()},
                   final_effort_limit_nm={name: float(effort_limit[index]) for name, index in indices.items()},
                   final_stiffness_nm_per_rad={name: float(stiffness[index]) for name, index in indices.items()},
                   final_damping_nm_s_per_rad={name: float(damping[index]) for name, index in indices.items()},
                   achieved_position_error_m={side: achieved_error[side][0] for side in SIDES},
                   achieved_orientation_error_deg={side: achieved_error[side][1] for side in SIDES},
                   position_peaks_m=peaks,
                   orientation_peak_deg={side: max(row[side][1] for row in settled) for side in SIDES})
            if max(peaks.values()) >= 0.02:
                raise RuntimeError(f"Cartesian tracking failed {label}: {peaks}")
    print("G123_TRACKING_PASS targets_per_arm=5 return_ready=1")
