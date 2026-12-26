"""Replay the reference closure on the standalone hand with a fixed cylinder."""
import csv
import gzip
import json
import traceback
from pathlib import Path

from isaaclab.app import AppLauncher

out = Path(__file__).resolve().parent
case = out.parent / "step3h-geometry-closure"
assets = Path("assets/robots/g1-23-inspire-dfx/independent-drives").resolve()
plan = json.loads((case / "plan.json").read_text())
with gzip.open(case / "grasp-lift.csv.gz", "rt") as infile:
    preclose = [row for row in csv.DictReader(infile) if row["phase"] == "final_approach"][-1]

app = AppLauncher(headless=True, device="cuda:0").app
try:
    import torch
    import warp as wp
    import isaaclab.sim as sim_utils
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.assets import Articulation, ArticulationCfg, RigidObject, RigidObjectCfg
    from isaaclab.utils.math import quat_from_matrix
    from pxr import Gf, Usd, UsdPhysics
    from tools.dfx_drive_mapping import DfxDriveMapping

    dt = 0.005
    sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=dt, device="cuda:0"))

    def pose(key):
        mat = torch.tensor(json.loads(preclose[key]), dtype=torch.float32)
        return tuple(mat[:3, 3].tolist()), tuple(quat_from_matrix(mat[:3, :3]).tolist())

    hand_pos, hand_rot = pose("palm_world")
    cylinder_pos, cylinder_rot = pose("bottle_world")
    robot = Articulation(ArticulationCfg(
        prim_path="/World/Hand",
        spawn=sim_utils.UsdFileCfg(
            usd_path=str(assets / "hand_left.usd/hand_left/hand_left.usda"),
            activate_contact_sensors=True,
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False, solver_position_iteration_count=8,
                solver_velocity_iteration_count=4)),
        init_state=ArticulationCfg.InitialStateCfg(pos=hand_pos, rot=hand_rot),
        actuators={"all": ImplicitActuatorCfg(joint_names_expr=[".*"], stiffness=80, damping=4)},
    ))
    sensor_path = "/World/FixedCylinder"
    cylinder = RigidObject(RigidObjectCfg(
        prim_path=sensor_path,
        init_state=RigidObjectCfg.InitialStateCfg(pos=cylinder_pos, rot=cylinder_rot),
        spawn=sim_utils.CylinderCfg(
            radius=.018, height=.35,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(kinematic_enabled=True),
            collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True),
            mass_props=sim_utils.MassPropertiesCfg(mass=.4), activate_contact_sensors=True,
            physics_material=sim_utils.RigidBodyMaterialCfg(
                static_friction=1.5, dynamic_friction=1.5, restitution=0.0)),
    ))
    # The converter's body0 points at the container Xform, which is not
    # a PhysX rigid actor. Anchor the diagnostic copy explicitly to world.
    joint = next(UsdPhysics.FixedJoint(prim) for prim in Usd.PrimRange(
        robot.stage.GetPrimAtPath("/World/Hand")) if prim.GetName() == "root_joint")
    joint.GetBody0Rel().SetTargets([])
    joint.GetLocalPos0Attr().Set(Gf.Vec3f(*hand_pos))
    joint.GetLocalRot0Attr().Set(Gf.Quatf(hand_rot[3], Gf.Vec3f(*hand_rot[:3])))
    sim.reset()
    names = robot.data.joint_names
    mapping = DfxDriveMapping(assets / "hand_left.mounts.json", names)

    def tensor(x):
        return x if isinstance(x, torch.Tensor) else wp.to_torch(x)

    max_force = tensor(robot.root_view.get_dof_max_forces())
    assert max_force.shape == (1, 12) and bool((max_force == 1).all())
    root_pose = robot.data.root_link_pose_w.torch[0]
    assert float((root_pose[:3] - root_pose.new_tensor(hand_pos)).abs().max()) < .0001, (root_pose.tolist(), hand_pos, hand_rot)
    assert abs(float(root_pose[3:] @ root_pose.new_tensor(hand_rot))) > .99999
    stage = robot.stage
    paths = [str(prim.GetPath()) for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/Hand"))
             if prim.HasAPI(UsdPhysics.RigidBodyAPI)]
    view = sim.physics_sim_view.create_rigid_contact_view(sensor_path, paths, max_contact_data_count=64)
    body_view = sim.physics_sim_view.create_rigid_body_view(paths + [sensor_path])
    setup = {
        "fixture": "fixed cylinder, fixed palm, Step 3H measured preclose pose",
        "dt_s": dt, "reported_fixed_base": robot.is_fixed_base, "paths": paths, "joint_names": list(names),
        "gravity": list(sim.cfg.gravity),
        "effort_Nm": max_force.tolist(),
        "stiffness": robot.data.joint_stiffness.torch.tolist(),
        "damping": robot.data.joint_damping.torch.tolist(),
        "materials": dict(zip(body_view.prim_paths, tensor(body_view.get_material_properties()).tolist())),
        "hand_mass_kg": float(tensor(robot.root_view.get_masses()).sum()),
        "effective_velocity_rad_s": robot.data.joint_vel_limits.torch.tolist(),
    }
    opened = robot.data.default_joint_pos.torch.clone()
    closed = opened.clone()
    closed[0, list(mapping.channels["left"])] = closed.new_tensor(plan["close_values_rad"])
    mapping.apply_followers(closed)
    limits = robot.data.joint_pos_limits.torch[0]
    ramp = plan["close_ramp_steps"]
    with (out / "fixed-cylinder.jsonl").open("x", buffering=1) as trace:
        def record(data):
            trace.write(json.dumps(data, allow_nan=False) + "\n")
        record(setup)
        for step in range(-160, ramp + 200):
            target = opened.lerp(closed, min(1, max(0, (step + 1) / ramp)))
            robot.set_joint_position_target(target)
            robot.write_data_to_sim()
            cylinder.write_data_to_sim()
            sim.step(render=False)
            robot.update(dt)
            cylinder.update(dt)
            matrix = tensor(view.get_contact_force_matrix(dt))[0]
            strengths, _, normals, distances, counts, offsets = map(tensor, view.get_contact_data(dt))
            count = int(counts.sum())
            contact_indices = [i for length, start in zip(counts[0].tolist(), offsets[0].tolist())
                               for i in range(start, start + length)]
            forces = strengths[contact_indices].reshape(-1).abs()
            nz = normals[contact_indices, 2].abs()
            bound = float((forces * (nz + 1.5 * (1 - nz.square()).clamp_min(0).sqrt())).sum())
            depth = max(0., -1000 * float(distances[contact_indices].min())) if count else 0.
            pose_now = robot.data.root_link_pose_w.torch[0]
            palm_shift = float((pose_now[:3] - pose_now.new_tensor(hand_pos)).norm())
            if palm_shift > .0001 or abs(float(pose_now[3:] @ pose_now.new_tensor(hand_rot))) < .999999:
                raise RuntimeError(f"Fixture moved at step {step}: {palm_shift} m")
            actual = robot.data.joint_pos.torch[0]
            excursion = max(0., float(torch.maximum(limits[:, 0] - actual, actual - limits[:, 1]).max()))
            record(dict(step=step, per_link_normal_N=matrix.tolist(), bound_N=bound,
                        penetration_mm=depth, excursion_rad=excursion, points=count, palm_shift_m=palm_shift,
                        actual_rad=actual.tolist(), target_rad=target[0].tolist(),
                        estimated_torque_Nm=robot.data.applied_torque.torch[0].tolist()))
            if (not bool(torch.isfinite(actual).all()) or excursion > .001 or depth > 2
                    or (step < 0 and count and bool((forces > 0).any()))):
                raise RuntimeError(f"Existing contact or joint guard at step {step}")
except Exception:
    traceback.print_exc()
    raise
finally:
    app.close()
