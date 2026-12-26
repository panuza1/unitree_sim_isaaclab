#!/usr/bin/env python3
"""P3.01: seeded G1_23 + DFX tabletop reset and no-contact pregrasp check."""
import argparse
from contextlib import ExitStack
import json
import math
import os
import random
import sys
from pathlib import Path

import torch
from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--usd", type=Path, required=True)
parser.add_argument("--drive-manifest", type=Path, required=True)
parser.add_argument("--table-usd", type=Path, default=Path("assets/objects/PackingTable/PackingTable.usd"))
parser.add_argument("--trace", type=Path, required=True)
parser.add_argument("--video", type=Path, required=True)
parser.add_argument("--seeds", default="0,1,2")
parser.add_argument("--table-collision-top-z", type=float, default=0.795)
parser.add_argument("--grasp-lift", action="store_true", help="also execute the P3.02 close, lift, and hold gate")
parser.add_argument("--gravity-source", choices=("pinocchio", "none"), default="pinocchio")
parser.add_argument("--diagnostic-only", action="store_true", help="stop after the measured grasp-pose approach")
parser.add_argument("--physics-gravity", type=float, default=-9.81)
parser.add_argument("--grasp-height-above-object", type=float, default=0.16)
parser.add_argument("--object-x", type=float, default=0.217)
parser.add_argument("--object-y", type=float, default=0.210)
parser.add_argument("--finger-reach-offset-local-y", type=float, default=0.0,
                    help="place the object this far along the hand-local +Y direction from the palm origin")
parser.add_argument("--grasp-orientation",
                    choices=("nominal", "p205-target1", "p205-target1-roll90", "p302-observed",
                             "p302-planned-y24", "p302-side-y22"),
                    default="nominal")
parser.add_argument("--staged-pregrasp-local-y", type=float, default=0.0,
                    help="first approach from this extra distance along hand-local +Y")
parser.add_argument("--staged-pregrasp-world-z", type=float, default=0.0,
                    help="first approach this far above the grasp pose in world Z")
parser.add_argument("--vision", type=Path, help="JSON configuration for RGB-D pre-grasp trials")
args = parser.parse_args()
vision = json.loads(args.vision.read_text()) if args.vision else None
if vision is not None and (args.grasp_lift or args.diagnostic_only or args.physics_gravity != -9.81):
    parser.error("Vision trials require the standard gravity and stop at pre-grasp")

args.table_usd = args.table_usd.resolve()
args.trace.parent.mkdir(parents=True, exist_ok=True)
args.video.parent.mkdir(parents=True, exist_ok=True)
trace = args.trace.open("w", buffering=1)


def record(**data):
    trace.write(json.dumps(data, allow_nan=False) + "\n")


app = AppLauncher(headless=True, enable_cameras=True, device="cuda:0").app
writer = None
try:
    import cv2
    import numpy as np
    import warp as wp
    import isaaclab.sim as sim_utils
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.assets import Articulation, ArticulationCfg, RigidObject, RigidObjectCfg
    from isaaclab.sensors import Camera, CameraCfg, ContactSensor, ContactSensorCfg
    from isaaclab.sim import SimulationCfg, SimulationContext
    from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg
    from pxr import Usd, UsdGeom, UsdPhysics
    from tools.dfx_drive_mapping import DfxDriveMapping
    from tools.g123_ik_bridge import G123IkBridge
    from tools.g123_ik_validation import errors, palm_mounts, pose, sim_palms

    sim = SimulationContext(SimulationCfg(dt=0.005, gravity=(0, 0, args.physics_gravity), device="cuda:0"))
    table_cfg = UsdFileCfg(
        usd_path=str(args.table_usd),
        rigid_props=sim_utils.RigidBodyPropertiesCfg(kinematic_enabled=True),
    )
    table_cfg.func("/World/PackingTable", table_cfg, translation=(0.0, 0.55, -0.2))
    object_cfg = RigidObjectCfg(
        prim_path="/World/Object",
        init_state=RigidObjectCfg.InitialStateCfg(pos=(-0.35, 0.40, 0.84), rot=(1, 0, 0, 0)),
        spawn=sim_utils.CylinderCfg(
            radius=0.018,
            height=0.35,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=False, retain_accelerations=False),
            mass_props=sim_utils.MassPropertiesCfg(mass=0.4),
            collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True),
            activate_contact_sensors=args.grasp_lift,
            physics_material=sim_utils.RigidBodyMaterialCfg(static_friction=1.5, dynamic_friction=1.5,
                                                             restitution=0.0),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.85, 0.12, 0.08)),
        ),
    )
    if vision is not None:
        from tools.g123_rgbd import BOTTLE_HEIGHT_M, PREGRASP_ABOVE_CAP_M, BottleDetector, localize

        scale = BOTTLE_HEIGHT_M / 0.204
        object_cfg.spawn = UsdFileCfg(
            usd_path=str((Path(os.environ.get("G123_SHARED_ROOT", ".")) / vision["bottle_usd"]).resolve()),
            scale=(scale, scale, scale),
        )
    obj = RigidObject(object_cfg)
    robot_cfg = ArticulationCfg(
        prim_path="/World/Robot",
        spawn=UsdFileCfg(
            usd_path=str(args.usd), activate_contact_sensors=True,
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False, solver_position_iteration_count=8,
                solver_velocity_iteration_count=4,
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            # P2.05's validated fixed-base pose for this G1_23 composite.
            pos=(-0.15, 0.0, 1.05), rot=(0.0, 0.0, 0.0, 1.0)
        ),
        actuators={"all": ImplicitActuatorCfg(joint_names_expr=[".*"], stiffness=80.0, damping=4.0)},
    )
    robot = Articulation(robot_cfg)
    stage = robot.stage
    if vision is not None:
        from pxr import UsdShade

        # Override the glass appearance for stable RGB-D returns in this fixture.
        for mesh, color in (("liquid", (0.035, 0.18, 0.085)), ("cap", (0.07, 0.26, 0.13))):
            material_path = f"/World/VisionMaterials/{mesh}"
            material_cfg = sim_utils.PreviewSurfaceCfg(diffuse_color=color, roughness=0.48)
            material_cfg.func(material_path, material_cfg)
            binding = UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(f"/World/Object/visual/{mesh}"))
            binding.Bind(UsdShade.Material.Get(stage, material_path))
        # Hide the imported wrist coordinate markers in this render session.
        for wrist in Usd.PrimRange(stage.GetPrimAtPath("/World/Robot")):
            if wrist.GetName() not in ("left_wrist_roll_rubber_hand", "right_wrist_roll_rubber_hand"):
                continue
            for child in wrist.GetChildren():
                binding = child.GetRelationship("material:binding")
                if (child.GetTypeName() in ("Cylinder", "Sphere") and binding
                    and any(path.name in ("red", "green", "blue") for path in binding.GetTargets())
                    and not child.HasAPI(UsdPhysics.CollisionAPI)):
                    UsdGeom.Imageable(child).MakeInvisible()
    contact_sensor = None
    wrist_object_sensor = None
    hand_paths = []
    if args.grasp_lift:
        root = stage.GetPrimAtPath("/World/Robot")
        hand_paths = [str(p.GetPath()) for p in Usd.PrimRange(root, Usd.TraverseInstanceProxies())
                      if p.HasAPI(UsdPhysics.RigidBodyAPI) and p.GetName().startswith("L_")]
        if not hand_paths:
            raise RuntimeError("P3.02 could not identify left DFX hand rigid bodies")
        contact_sensor = ContactSensor(ContactSensorCfg(
            prim_path="/World/Object", filter_prim_paths_expr=hand_paths,
        ))
        wrist_path = next(str(p.GetPath()) for p in Usd.PrimRange(root, Usd.TraverseInstanceProxies())
                          if p.HasAPI(UsdPhysics.RigidBodyAPI) and p.GetName() == "left_wrist_roll_rubber_hand")
        wrist_object_sensor = ContactSensor(ContactSensorCfg(
            prim_path=wrist_path, filter_prim_paths_expr=["/World/Object"],
        ))
    light = sim_utils.DomeLightCfg(intensity=2500.0)
    light.func("/World/VideoLight", light)
    camera = Camera(CameraCfg(
        prim_path="/World/P301Camera", width=800, height=600, data_types=["rgb"],
        spawn=sim_utils.PinholeCameraCfg(focal_length=24.0),
    ))
    if vision is not None:
        rgbd = Camera(CameraCfg(
            prim_path="/World/ReachRGBD", width=960, height=720,
            data_types=["rgb", "distance_to_image_plane"],
            spawn=sim_utils.PinholeCameraCfg(focal_length=24.0, clipping_range=(0.05, 4.0)),
        ))
    writer = cv2.VideoWriter(str(args.video), cv2.CAP_OPENCV_MJPEG,
                             cv2.VideoWriter_fourcc(*"MJPG"), 20, (800, 600))
    if not writer.isOpened():
        raise RuntimeError("Could not open P3.01 video output")
    sim.reset()
    print("P301_SCENE_READY", flush=True)
    names = list(robot.data.joint_names)
    drive = DfxDriveMapping(args.drive_manifest, names)
    nominal = robot.data.default_joint_pos.torch.clone()
    drive.apply_followers(nominal)
    robot.set_joint_position_target(nominal)
    mounts = palm_mounts(stage, nominal.device)
    robot_root = stage.GetPrimAtPath("/World/Robot")
    body_paths = [str(p.GetPath()) for p in Usd.PrimRange(robot_root, Usd.TraverseInstanceProxies())
                  if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    if not body_paths:
        raise RuntimeError("P3.01 found no robot rigid bodies for contact check")
    robot_contact = sim.physics_sim_view.create_rigid_contact_view(body_paths)
    print(f"P301_CONTACT_VIEW bodies={len(body_paths)}", flush=True)
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    table_bounds = bbox.ComputeWorldBound(stage.GetPrimAtPath("/World/PackingTable")).GetRange()
    table_top_z = float(table_bounds.GetMax()[2])
    print(f"P301_TABLE_BOUNDS z_top={table_top_z:.6f}", flush=True)
    dt = sim.get_physics_dt()
    seeds = [int(s) for s in args.seeds.split(",")]
    if vision is None and (len(seeds) != 3 or len(set(seeds)) != 3):
        raise ValueError("P3.01 requires exactly three distinct deterministic seeds")

    with ExitStack() as stack:
        bridge = stack.enter_context(G123IkBridge(record))
        trials = list(seeds)
        if vision is not None:
            detector = stack.enter_context(BottleDetector(vision["detector_python"], vision["weights"]))
            trials = vision["positions_xy_m"]
            if not trials:
                raise ValueError("No vision trials configured")
            rgbd.set_world_poses_from_view(nominal.new_tensor([vision["camera_eye_world_m"]]),
                                           nominal.new_tensor([vision["camera_look_at_world_m"]]))
            record(type="vision_config", config=vision)
        vision_passes = 0
        video_frames = 0
        joint_index = {name: names.index(name) for name in bridge.names}
        arm_indices = [joint_index[name] for name in bridge.names]
        feedforward_mode = "pinocchio"

        def named(q):
            return {name: float(q[index]) for name, index in joint_index.items()}

        def set_feedforward():
            if feedforward_mode == "none":
                value = nominal.new_zeros((1, len(bridge.names)))
                robot.actuators.target_command.set_effort_index(value=value, joint_ids=arm_indices)
                return {name: 0.0 for name in bridge.names}
            gravity = bridge.call("gravity", joints_rad=named(robot.data.joint_pos.torch[0]))["gravity_effort_nm"]
            value = nominal.new_tensor([gravity[name] for name in bridge.names]).unsqueeze(0)
            robot.actuators.target_command.set_effort_index(value=value, joint_ids=arm_indices)
            return gravity

        def hand_object_contact():
            if contact_sensor is None:
                return 0.0
            contact_sensor.update(dt, force_recompute=True)
            matrix = contact_sensor.data.force_matrix_w.torch
            if matrix.ndim == 4:
                matrix = matrix[0, 0]
            elif matrix.ndim == 3:
                matrix = matrix[0]
            return float(matrix.norm(dim=-1).sum())

        def wrist_object_contact():
            if wrist_object_sensor is None:
                return 0.0
            wrist_object_sensor.update(dt, force_recompute=True)
            matrix = wrist_object_sensor.data.force_matrix_w.torch
            if matrix.ndim == 4:
                matrix = matrix[0, 0]
            elif matrix.ndim == 3:
                matrix = matrix[0]
            return float(matrix.norm(dim=-1).sum())

        def robot_contact_sample():
            force = robot_contact.get_net_contact_forces(dt=dt)
            if not isinstance(force, torch.Tensor):
                force = wp.to_torch(force)
            norms = force.norm(dim=-1)
            count = min(5, norms.numel())
            values, indices = torch.topk(norms, count)
            details = [{"path": body_paths[int(index)], "force_N": float(value)}
                       for value, index in zip(values, indices)]
            return float(norms.max()), details

        def vision_video_frame(index, phase, inset=None):
            camera.update(0.05, force_recompute=True)
            frame = cv2.cvtColor(camera.data.output["rgb"].torch[0, ..., :3].cpu().numpy(), cv2.COLOR_RGB2BGR)
            if inset is not None:
                frame[38:218, 552:792] = cv2.resize(inset, (240, 180))
            cv2.putText(frame, f"GB10 | Trial {index + 1} | {phase}", (10, 27),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
            writer.write(frame)
            return 1

        if vision is not None:
            camera.set_world_poses_from_view(nominal.new_tensor([[0.83, -0.59, 1.52]]),
                                             nominal.new_tensor([[0.04, 0.18, 1.09]]))

        def camera_frame(focus):
            # Keep the object and grasp region in frame from above tabletop level.
            focus = focus.reshape(1, 3)
            camera.set_world_poses_from_view(focus + focus.new_tensor([[0.38, -0.42, 0.34]]), focus)
            camera.update(0.05, force_recompute=True)
            writer.write(cv2.cvtColor(camera.data.output["rgb"].torch[0, ..., :3].cpu().numpy(), cv2.COLOR_RGB2BGR))

        def object_pose_world():
            state = obj.data.root_state_w.torch[0]
            return pose(state[:3], state[3:7])

        def palm_world(side):
            base_index = robot.data.body_names.index("pelvis")
            base = pose(robot.data.body_link_pos_w.torch[0, base_index],
                        robot.data.body_link_quat_w.torch[0, base_index])
            return base @ sim_palms(robot, mounts)[side]

        for trial, fixture in enumerate(trials):
            seed = fixture if vision is None else trial
            first_video_frame = video_frames
            rng = random.Random(seed)
            offset = (rng.uniform(-0.005, 0.005), rng.uniform(-0.005, 0.005))
            # The source scene pose was outside this G1_23 arm's measured
            # workspace (50 mm IK residual). Use the same table and cylinder
            # at a pose whose upstream IK residual was measured at 7.4 mm.
            # Small seeded offsets remain inside that reachable tabletop region.
            object_xyz = (args.object_x + offset[0], args.object_y + offset[1],
                          args.table_collision_top_z + 0.175 + 0.003)
            if vision is None:
                object_pose = nominal.new_tensor([[*object_xyz, 1.0, 0.0, 0.0, 0.0]])
            else:
                x, y = fixture
                object_pose = nominal.new_tensor([[x, y, args.table_collision_top_z + 0.003, 0, 0, 0, 1]])
            obj.write_root_pose_to_sim(object_pose)
            obj.write_root_velocity_to_sim(torch.zeros((1, 6), device=nominal.device))
            robot.write_joint_state_to_sim_index(position=nominal, velocity=torch.zeros_like(nominal))
            drive.apply_followers(nominal)
            for step in range(200):
                robot.set_joint_position_target(nominal)
                set_feedforward()
                robot.write_data_to_sim()
                obj.write_data_to_sim()
                sim.step(render=step % 10 == 0)
                robot.update(dt)
                obj.update(dt)
                if vision is not None:
                    reset_contact, links = robot_contact_sample()
                    if reset_contact > 1e-5:
                        record(type="vision_safety_abort", trial=trial, phase="reset",
                               peak_contact_force_N=reset_contact, links=links)
                        raise RuntimeError("Contact during vision trial reset")
                    if step % 10 == 0:
                        video_frames += vision_video_frame(trial, "settle")
                elif step % 10 == 0:
                    focus = torch.tensor([[-0.20, 0.40, 0.88]], device=nominal.device)
                    camera_frame(focus[0])

            print(f"P301_RESET_SETTLED seed={seed}", flush=True)
            force = robot_contact.get_net_contact_forces(dt=dt)
            if not isinstance(force, torch.Tensor):
                force = wp.to_torch(force)
            print(f"P301_CONTACT_QUERY_DONE seed={seed}", flush=True)
            robot_force = float(force.norm(dim=-1).max())
            object_state = obj.data.root_state_w.torch[0]
            robot_state = robot.data.joint_pos.torch[0]
            object_bottom_z = float(object_state[2] - (0.175 if vision is None else 0.0))
            force_norm = force.norm(dim=-1)
            top_count = min(5, force_norm.numel())
            top_values, top_indices = torch.topk(force_norm, top_count)
            contact_links = [
                {"path": body_paths[int(index)], "force_N": float(value)}
                for value, index in zip(top_values, top_indices)
            ]
            record(type="p301_reset_state", seed=seed, object_world_m=object_state[:3].tolist(),
                   object_bottom_z_m=object_bottom_z, table_top_z_m=table_top_z,
                   table_bounds_world_m={"min": list(table_bounds.GetMin()), "max": list(table_bounds.GetMax())},
                   robot_contact_force_N=robot_force, top_contact_links=contact_links,
                   ankle_positions_world_m={name: robot.data.body_link_pos_w.torch[0, robot.data.body_names.index(name)].tolist()
                                            for name in ("left_ankle_roll_link", "right_ankle_roll_link")})
            print(f"P301_RESET_STATE seed={seed} object_z={float(object_state[2]):.6f} bottom_z={object_bottom_z:.6f} robot_contact_N={robot_force:.6g} links={contact_links}", flush=True)
            if not bool(torch.isfinite(robot_state).all()) or not bool(torch.isfinite(object_state).all()):
                raise RuntimeError(f"Seed {seed}: non-finite reset state")
            if robot_force > 1e-5:
                raise RuntimeError(f"Seed {seed}: robot has unintended contact during reset: {robot_force} N; links={contact_links}")
            if vision is None and abs(object_bottom_z - args.table_collision_top_z) > 0.03:
                raise RuntimeError(f"Seed {seed}: object is not settled on tabletop; bottom={object_bottom_z:g} measured collision top={args.table_collision_top_z:g}")
            object_start_pos = object_state[:3].clone()

            base_i = robot.data.body_names.index("pelvis")
            base_world = pose(robot.data.body_link_pos_w.torch[0, base_i], robot.data.body_link_quat_w.torch[0, base_i])
            base_inverse = torch.linalg.inv(base_world)
            ready_fk = bridge.call("fk", joints_rad=named(nominal[0]))["palms"]
            ready_base = {side: nominal.new_tensor(matrix) for side, matrix in ready_fk.items()}
            target_world = base_world @ ready_base["left"]
            if vision is None:
                target_world[:3, 3] = object_state[:3] + nominal.new_tensor([0.0, 0.0, 0.255])
            else:
                # Both rendered streams come from one paused simulation tick.
                rgbd.update(dt, force_recompute=True)
                bgr = cv2.cvtColor(rgbd.data.output["rgb"].torch[0, ..., :3].cpu().numpy(), cv2.COLOR_RGB2BGR)
                image = args.trace.parent / f"trial-{trial + 1:02d}-rgb.png"
                if not cv2.imwrite(str(image), bgr):
                    raise OSError(f"Could not save {image}")
                depth_snapshot = rgbd.data
                np.savez_compressed(
                    image.with_name(image.stem.replace("-rgb", "-depth") + ".npz"),
                    depth_m=depth_snapshot.output["distance_to_image_plane"].torch[0].cpu().numpy(),
                    intrinsics=depth_snapshot.intrinsic_matrices.torch[0].cpu().numpy(),
                    camera_world_position_m=depth_snapshot.pos_w.torch[0].cpu().numpy(),
                    camera_optical_to_world_xyzw=depth_snapshot.quat_w_ros.torch[0].cpu().numpy(),
                )
                prediction = detector.detect(image)
                detections = prediction["detections"]
                evidence = {"trial": trial, "fixture_xy_m": fixture, **prediction}
                try:
                    if len(detections) != 1:
                        raise ValueError(f"Expected one bottle detection, found {len(detections)}")
                    box = detections[0]["box_xyxy"]
                    x1, y1, x2, y2 = map(round, box)
                    cv2.rectangle(bgr, (x1, y1), (x2, y2), (0, 255, 0), 3)
                    estimate, calibration = localize(rgbd, box)
                    bottle_world = object_pose_world()
                    bottle_axis = bottle_world[:3, 2]
                    truth_center = object_start_pos + bottle_axis * (BOTTLE_HEIGHT_M / 2)
                    target_offset = nominal.new_tensor([0, 0, BOTTLE_HEIGHT_M / 2 + PREGRASP_ABOVE_CAP_M])
                    # Evaluation references have no input to the IK request.
                    vision_error = float((estimate - truth_center).norm())
                    evidence.update(estimated_center_world_m=estimate.tolist(),
                                    ground_truth_center_world_m=truth_center.tolist(),
                                    localization_error_m=vision_error,
                                    localization_xyz_error_m=(estimate - truth_center).tolist(),
                                    camera_optical_to_base=(base_inverse @ pose(
                                        rgbd.data.pos_w.torch[0], rgbd.data.quat_w_ros.torch[0])).tolist(),
                                    **calibration)
                    target_world[:3, 3] = estimate + target_offset
                except ValueError as exc:
                    video_frames += vision_video_frame(trial, "perception rejected", bgr)
                    record(type="vision_trial", status="perception_rejected", reason=str(exc),
                           video_frames=[first_video_frame, video_frames], **evidence)
                    print(f"VISION_TRIAL {trial + 1}: {exc}", flush=True)
                    continue
                video_frames += vision_video_frame(trial, "bottle localized", bgr)
                bridge.call("reset_filter", joints_rad=named(robot.data.joint_pos.torch[0]))
            target_base = base_inverse @ target_world
            palms = {"left": target_base.tolist(), "right": ready_base["right"].tolist()}
            try:
                reply = bridge.call("solve", joints_rad=named(robot.data.joint_pos.torch[0]), palms=palms)
            except RuntimeError as exc:
                if vision is None:
                    raise
                video_frames += vision_video_frame(trial, "IK rejected", bgr)
                record(type="vision_trial", status="ik_rejected", reason=str(exc),
                       video_frames=[first_video_frame, video_frames], **evidence)
                continue
            finish = nominal.clone()
            limits = robot.data.joint_pos_limits.torch[0]
            for name, value in reply["joints_rad"].items():
                index = joint_index[name]
                if not float(limits[index, 0]) <= value <= float(limits[index, 1]):
                    raise RuntimeError(f"Seed {seed}: IK setpoint violates {name} limit")
                finish[0, index] = value
            desired = {side: nominal.new_tensor(palms[side]) for side in ("left", "right")}
            ik_residual = {side: errors(nominal.new_tensor(reply["palms"][side]), desired[side])
                           for side in ("left", "right")}
            if vision is not None and max(value[0] for value in ik_residual.values()) >= 0.02:
                video_frames += vision_video_frame(trial, "IK residual rejected", bgr)
                record(type="vision_trial", status="ik_rejected",
                       solver_residual_m={side: value[0] for side, value in ik_residual.items()},
                       video_frames=[first_video_frame, video_frames], **evidence)
                continue
            peak_contact = 0.0
            peak_contact_links = []
            for step in range(70 + 200):
                alpha = min(1.0, (step + 1) / 70)
                target = nominal.lerp(finish, alpha)
                robot.set_joint_position_target(target)
                set_feedforward()
                robot.write_data_to_sim()
                sim.step(render=step % 10 == 0)
                robot.update(dt)
                obj.update(dt)
                force = robot_contact.get_net_contact_forces(dt=dt)
                if not isinstance(force, torch.Tensor):
                    force = wp.to_torch(force)
                force_norm = force.norm(dim=-1)
                current_peak = float(force_norm.max())
                if current_peak > peak_contact:
                    peak_contact = current_peak
                    top_values, top_indices = torch.topk(force_norm, min(5, force_norm.numel()))
                    peak_contact_links = [{"path": body_paths[int(index)], "force_N": float(value)}
                                          for value, index in zip(top_values, top_indices)]
                if vision is not None:
                    if current_peak > 1e-5:
                        video_frames += vision_video_frame(trial, "contact abort", bgr)
                        record(type="vision_trial", status="contact_abort", peak_contact_force_N=peak_contact,
                               top_contact_links=peak_contact_links,
                               video_frames=[first_video_frame, video_frames], **evidence)
                        raise RuntimeError("Contact during vision-guided reach")
                    if step % 10 == 0:
                        video_frames += vision_video_frame(trial, "reach" if step < 70 else "pre-grasp hold", bgr)
                elif step % 10 == 0:
                    actual = sim_palms(robot, mounts)
                    focus = torch.stack([actual["left"][:3, 3], actual["right"][:3, 3]]).mean(0)
                    camera.set_world_poses_from_view(focus[None] + focus.new_tensor([[0.65, -0.55, 0.35]]), focus[None])
                    camera.update(0.05, force_recompute=True)
                    writer.write(cv2.cvtColor(camera.data.output["rgb"].torch[0, ..., :3].cpu().numpy(), cv2.COLOR_RGB2BGR))
            actual = sim_palms(robot, mounts)
            position_error = {side: errors(actual[side], desired[side])[0] for side in ("left", "right")}
            orientation_error = {side: errors(actual[side], desired[side])[1] for side in ("left", "right")}
            if vision is not None:
                achieved = (base_world @ actual["left"])[:3, 3]
                truth_target = truth_center + bottle_axis * (BOTTLE_HEIGHT_M / 2)
                truth_target[2] += PREGRASP_ABOVE_CAP_M
                task_error = float((achieved - truth_target).norm())
                object_drift = float((obj.data.root_state_w.torch[0, :3] - object_start_pos).norm())
                passed = (vision_error < 0.02 and max(position_error.values()) < 0.02
                          and task_error < 0.02 and object_drift < 0.002)
                vision_passes += int(passed)
                video_frames += vision_video_frame(trial, f"pre-grasp | error {task_error * 1000:.1f} mm", bgr)
                record(type="vision_trial", status="pass" if passed else "evaluation_failed",
                       desired_pregrasp_world_m=target_world[:3, 3].tolist(),
                       ground_truth_pregrasp_world_m=truth_target.tolist(),
                       achieved_palm_world_m=achieved.tolist(), task_reach_error_m=task_error,
                       command_tracking_error_m=position_error, orientation_error_deg=orientation_error,
                       solver_residual_m={side: value[0] for side, value in ik_residual.items()},
                       peak_contact_force_N=peak_contact, object_drift_m=object_drift,
                       video_frames=[first_video_frame, video_frames], **evidence)
                print(f"VISION_TRIAL {trial + 1}: pass={passed} "
                      f"localization_mm={vision_error * 1000:.2f} reach_mm={task_error * 1000:.2f}", flush=True)
                continue
            if peak_contact > 1e-5:
                record(type="p301_pregrasp_contact_failure", seed=seed, peak_contact_force_N=peak_contact,
                       top_contact_links=peak_contact_links, object_world_m=object_pose_world()[:3, 3].tolist())
                raise RuntimeError(f"Seed {seed}: unintended contact during pregrasp {peak_contact} N")
            if max(position_error.values()) >= 0.02:
                raise RuntimeError(f"Seed {seed}: pregrasp error exceeds 20 mm: {position_error}")
            record(type="p301_seed_pass", seed=seed, trial=trial, object_world_m=object_state[:3].tolist(),
                   object_bottom_z_m=object_bottom_z, table_collision_top_z_m=args.table_collision_top_z,
                   robot_contact_force_reset_N=robot_force, robot_contact_force_peak_N=peak_contact,
                   base_world_pose=base_world.tolist(), pregrasp_world_pose=target_world.tolist(),
                   solver_fk_residual_m={side: ik_residual[side][0] for side in ik_residual},
                   solver_fk_orientation_residual_deg={side: ik_residual[side][1] for side in ik_residual},
                   achieved_position_error_m=position_error, achieved_orientation_error_deg=orientation_error,
                   final_joint_positions_rad=named(robot.data.joint_pos.torch[0]))
            print(f"P301_SEED_PASS seed={seed} pregrasp_mm={max(position_error.values())*1000:.3f} contact_N={peak_contact:.6g}")
            if args.grasp_lift:
                grasp_world = target_world.clone()
                if args.grasp_orientation in ("p205-target1", "p205-target1-roll90", "p302-observed",
                                               "p302-planned-y24", "p302-side-y22"):
                    orientation_seed = nominal.clone()
                    if args.grasp_orientation == "p302-side-y22":
                        # Measured P2.05 target_3 settled configuration.
                        fixture = (-0.0955184847, 0.1810164303, 0.0663692430,
                                   0.8498678207, 0.0213130713)
                        right_fixture = (-0.0958452895, -0.1767562777, -0.0679478720,
                                         0.8497830033, -0.0168740638)
                    elif args.grasp_orientation in ("p302-observed", "p302-planned-y24"):
                        fixture = (-0.4390216172, 0.4947233796, -0.3078852892, 0.5092965364, 0.7390452623)
                        if args.grasp_orientation == "p302-planned-y24":
                            fixture = (*fixture[:4], fixture[4] + 0.8)
                    else:
                        wrist_roll = -0.12 + (math.pi / 2 if args.grasp_orientation == "p205-target1-roll90" else 0.0)
                        fixture = (-0.30, 0.13, 0.08, 0.46, wrist_roll)
                    for suffix, value in zip(("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll"), fixture):
                        orientation_seed[0, joint_index[f"left_{suffix}_joint"]] = value
                    if args.grasp_orientation == "p302-side-y22":
                        for suffix, value in zip(("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll"), right_fixture):
                            orientation_seed[0, joint_index[f"right_{suffix}_joint"]] = value
                    orientation_fk = bridge.call("fk", joints_rad=named(orientation_seed[0]))["palms"]["left"]
                    target_orientation_base = nominal.new_tensor(orientation_fk)
                    grasp_world[:3, :3] = (base_world[:3, :3] @ target_orientation_base[:3, :3])
                if args.finger_reach_offset_local_y:
                    # Inspire finger roots/tips are at local y ~= -0.136/-0.176 m.
                    # Put the object under those fingers, away from the wrist/palm origin.
                    local_offset = nominal.new_tensor([0.0, args.finger_reach_offset_local_y, 0.0])
                    grasp_world[:3, 3] = object_start_pos + grasp_world[:3, :3] @ local_offset
                else:
                    grasp_world[2, 3] = object_start_pos[2] + args.grasp_height_above_object
                grasp_base = base_inverse @ grasp_world
                grasp_palms = {"left": grasp_base.tolist(), "right": ready_base["right"].tolist()}
                orientation_setup = []
                if args.finger_reach_offset_local_y and args.grasp_orientation not in (
                        "p302-observed", "p302-planned-y24", "p302-side-y22"):
                    # Solve a fixed point between the reachable five-DoF palm
                    # orientation and the URDF-derived object-to-finger offset.
                    object_local = nominal.new_tensor([0.0, -args.finger_reach_offset_local_y, 0.0])
                    for pose_iteration in range(3):
                        grasp_base = base_inverse @ grasp_world
                        grasp_palms["left"] = grasp_base.tolist()
                        seed_q = robot.data.joint_pos.torch.clone()
                        for _ in range(4):
                            orientation_reply = bridge.call("solve", joints_rad=named(seed_q[0]),
                                                            palms=grasp_palms)
                        solved_left = nominal.new_tensor(orientation_reply["palms"]["left"])
                        pose_residual = errors(solved_left, grasp_base)
                        orientation_setup.append({
                            "iteration": pose_iteration + 1,
                            "solver_position_residual_m": pose_residual[0],
                            "solver_orientation_residual_deg": pose_residual[1],
                            "solution_joints_rad": orientation_reply["joints_rad"],
                            "requested_palm_world_m": grasp_world[:3, 3].tolist(),
                        })
                        if pose_iteration < 2:
                            grasp_world[:3, :3] = base_world[:3, :3] @ solved_left[:3, :3]
                            grasp_world[:3, 3] = object_start_pos - grasp_world[:3, :3] @ object_local
                stage_history = []
                stage_world = None
                if args.staged_pregrasp_local_y or args.staged_pregrasp_world_z:
                    if args.staged_pregrasp_world_z:
                        # First retreat vertically from the accepted neutral
                        # P3.01 pregrasp. Reorient only after the hand is clear.
                        lift_world = target_world.clone()
                        lift_world[2, 3] += 0.05
                        lift_desired = base_inverse @ lift_world
                        lift_start = robot.data.joint_pos.torch.clone()
                        lift_actual = sim_palms(robot, mounts)
                        lift_fk = bridge.call("fk", joints_rad=named(lift_start[0]))["palms"]
                        lift_adjusted = {"left": lift_desired,
                                         "right": nominal.new_tensor(ready_base["right"])}
                        for side in ("left", "right"):
                            lift_adjusted[side][:3, 3] += nominal.new_tensor(lift_fk[side])[:3, 3] \
                                - lift_actual[side][:3, 3]
                        bridge.call("reset_filter", joints_rad=named(lift_start[0]))
                        lift_reply = bridge.call(
                            "solve", joints_rad=named(lift_start[0]),
                            palms={side: matrix.tolist() for side, matrix in lift_adjusted.items()})
                        lift_residual = {side: errors(nominal.new_tensor(lift_reply["palms"][side]),
                                                      lift_adjusted[side]) for side in ("left", "right")}
                        if max(lift_residual[side][0] for side in ("left", "right")) >= 0.02:
                            raise RuntimeError(f"Seed {seed}: neutral vertical clearance waypoint is unreachable: "
                                               f"{lift_residual}")
                        lift_target = lift_start.clone()
                        for name, value in lift_reply["joints_rad"].items():
                            index = joint_index[name]
                            if not float(limits[index, 0]) <= value <= float(limits[index, 1]):
                                raise RuntimeError(f"Seed {seed}: clearance waypoint violates {name} limit")
                            lift_target[0, index] = value
                        lift_contact = 0.0
                        for step in range(70 + 100):
                            target = lift_start.lerp(lift_target, min(1.0, (step + 1) / 70))
                            robot.set_joint_position_target(target)
                            set_feedforward()
                            robot.write_data_to_sim()
                            obj.write_data_to_sim()
                            sim.step(render=step % 10 == 0)
                            robot.update(dt)
                            obj.update(dt)
                            force, _ = robot_contact_sample()
                            lift_contact = max(lift_contact, force)
                            if step % 10 == 0:
                                camera_frame(object_pose_world()[:3, 3])
                        lift_measured = {side: errors(sim_palms(robot, mounts)[side],
                                                     {"left": lift_desired,
                                                      "right": nominal.new_tensor(ready_base["right"])}[side])
                                         for side in ("left", "right")}
                        record(type="p302_neutral_clearance_lift", seed=seed,
                               lift_target_world_m=lift_world[:3, 3].tolist(),
                               solver_position_residual_m={s: lift_residual[s][0] for s in ("left", "right")},
                               measured_position_error_m={s: lift_measured[s][0] for s in ("left", "right")},
                               robot_contact_peak_N=lift_contact,
                               object_world_m=object_pose_world()[:3, 3].tolist())
                        if lift_contact > 0.1:
                            raise RuntimeError(f"Seed {seed}: neutral clearance lift contacted the scene: "
                                               f"{lift_contact} N")
                    stage_world = grasp_world.clone()
                    stage_world[:3, 3] += stage_world[:3, :3] @ nominal.new_tensor(
                        [0.0, args.staged_pregrasp_local_y, 0.0])
                    stage_world[2, 3] += args.staged_pregrasp_world_z
                    stage_base = base_inverse @ stage_world
                    stage_desired = {"left": stage_base, "right": nominal.new_tensor(ready_base["right"])}
                    for stage_iteration in range(3):
                        stage_start = robot.data.joint_pos.torch.clone()
                        stage_actual_before = sim_palms(robot, mounts)
                        stage_fk = bridge.call("fk", joints_rad=named(stage_start[0]))["palms"]
                        stage_adjusted = {side: matrix.clone() for side, matrix in stage_desired.items()}
                        for side in ("left", "right"):
                            stage_adjusted[side][:3, 3] += nominal.new_tensor(stage_fk[side])[:3, 3] \
                                - stage_actual_before[side][:3, 3]
                        stage_request = {side: matrix.tolist() for side, matrix in stage_adjusted.items()}
                        bridge.call("reset_filter", joints_rad=named(stage_start[0]))
                        stage_reply = bridge.call("solve", joints_rad=named(stage_start[0]),
                                                  palms=stage_request)
                        stage_target_q = stage_start.clone()
                        for name, value in stage_reply["joints_rad"].items():
                            index = joint_index[name]
                            if not float(limits[index, 0]) <= value <= float(limits[index, 1]):
                                raise RuntimeError(f"Seed {seed}: staged pregrasp violates {name} limit")
                            stage_target_q[0, index] = value
                        stage_solver_error = {side: errors(nominal.new_tensor(stage_reply["palms"][side]),
                                                           stage_adjusted[side])
                                              for side in ("left", "right")}
                        stage_robot_contact_N = 0.0
                        stage_wrist_contact_N = 0.0
                        for step in range(70 + 400):
                            target = stage_start.lerp(stage_target_q, min(1.0, (step + 1) / 70))
                            robot.set_joint_position_target(target)
                            set_feedforward()
                            robot.write_data_to_sim()
                            obj.write_data_to_sim()
                            sim.step(render=step % 10 == 0)
                            robot.update(dt)
                            obj.update(dt)
                            _, stage_links = robot_contact_sample()
                            stage_robot_contact_N = max(stage_robot_contact_N, stage_links[0]["force_N"])
                            stage_wrist_contact_N = max(stage_wrist_contact_N, wrist_object_contact())
                            if step % 10 == 0:
                                camera_frame(object_pose_world()[:3, 3])
                        stage_actual = sim_palms(robot, mounts)
                        stage_error = {side: errors(stage_actual[side], stage_desired[side])
                                       for side in ("left", "right")}
                        stage_history.append({
                            "iteration": stage_iteration + 1,
                            "solver_position_residual_m": {side: stage_solver_error[side][0]
                                                            for side in ("left", "right")},
                            "solver_orientation_residual_deg": {side: stage_solver_error[side][1]
                                                                for side in ("left", "right")},
                            "measured_position_error_m": {side: stage_error[side][0] for side in ("left", "right")},
                            "measured_orientation_error_deg": {side: stage_error[side][1]
                                                                for side in ("left", "right")},
                            "robot_contact_peak_N": stage_robot_contact_N,
                            "wrist_object_peak_N": stage_wrist_contact_N,
                            "joint_target_margin_rad": {
                                name: float(min(stage_target_q[0, joint_index[name]] - limits[joint_index[name], 0],
                                                limits[joint_index[name], 1] - stage_target_q[0, joint_index[name]]))
                                for name in bridge.names
                            },
                            "joint_targets_rad": named(stage_target_q[0]),
                            "joint_measured_rad": named(robot.data.joint_pos.torch[0]),
                        })
                        if max(stage_error[side][0] for side in ("left", "right")) < 0.015:
                            break
                    record(type="p302_staged_pregrasp", seed=seed,
                           stage_target_world_m=stage_world[:3, 3].tolist(),
                           history=stage_history)
                    stage_last = stage_history[-1]
                    if (max(stage_last["measured_position_error_m"].values()) >= 0.02
                            or stage_last["robot_contact_peak_N"] > 1e-5
                            or stage_last["wrist_object_peak_N"] > 1e-5):
                        raise RuntimeError(f"Seed {seed}: staged pregrasp failed tracking/contact gate: {stage_last}")
                original_grasp_base = {side: nominal.new_tensor(value) for side, value in grasp_palms.items()}
                grasp_q = robot.data.joint_pos.torch.clone()
                grasp_solver_residual = None
                correction_rows = []
                # Keep reset and the accepted no-contact pregrasp identical;
                # only the grasp approach changes for the gravity diagnostic.
                feedforward_mode = args.gravity_source
                # Reuse P2.05's measured-palm/FK positional correction with
                # the existing IK worker, at most three corrections. Keep the
                # requested orientation fixed and score position separately.
                for correction in range(3):
                    measured_q = robot.data.joint_pos.torch.clone()
                    actual_before = sim_palms(robot, mounts)
                    fk_reply = bridge.call("fk", joints_rad=named(measured_q[0]))
                    adjusted_grasp = {side: matrix.clone() for side, matrix in original_grasp_base.items()}
                    for side in ("left", "right"):
                        kinematic = nominal.new_tensor(fk_reply["palms"][side])
                        adjusted_grasp[side][:3, 3] += kinematic[:3, 3] - actual_before[side][:3, 3]
                    request = {side: matrix.tolist() for side, matrix in adjusted_grasp.items()}
                    ik_seed_q = measured_q.clone()
                    if args.grasp_orientation == "p302-side-y22":
                        # Seed the known reachable branch from P2.05; this is
                        # solver initialization only, not an applied command.
                        ik_seed_q[0, arm_indices] = orientation_seed[0, arm_indices]
                    bridge.call("reset_filter", joints_rad=named(ik_seed_q[0]))
                    grasp_reply = bridge.call("solve", joints_rad=named(ik_seed_q[0]), palms=request)
                    grasp_q = measured_q.clone()
                    for name, value in grasp_reply["joints_rad"].items():
                        index = joint_index[name]
                        if not float(limits[index, 0]) <= value <= float(limits[index, 1]):
                            raise RuntimeError(f"Seed {seed}: grasp IK setpoint violates {name} limit")
                        grasp_q[0, index] = value
                    grasp_solver_residual = {
                        side: errors(nominal.new_tensor(grasp_reply["palms"][side]), adjusted_grasp[side])
                        for side in ("left", "right")
                    }
                    if max(grasp_solver_residual[side][0] for side in ("left", "right")) >= 0.02:
                        raise RuntimeError(f"Seed {seed}: corrected grasp IK residual exceeds 20 mm: "
                                           f"{grasp_solver_residual}")
                    correction_peak_contact = 0.0
                    correction_contact_links = []
                    correction_peak_dfx_object_N = 0.0
                    correction_peak_wrist_object_N = 0.0
                    waypoint_rows = []
                    if stage_world is None or not args.staged_pregrasp_world_z:
                        waypoint_targets = [(1.0, adjusted_grasp, grasp_q)]
                    else:
                        waypoint_targets = []
                        # The measured 10% waypoint has >30 mm residual for
                        # this branch. Start at the first reachable 20% pose.
                        for waypoint_index in range(2, 11):
                            fraction = waypoint_index / 10.0
                            waypoint_world = grasp_world.clone()
                            waypoint_world[:3, 3] = stage_world[:3, 3].lerp(
                                grasp_world[:3, 3], fraction)
                            waypoint_desired = base_inverse @ waypoint_world
                            current_waypoint_q = robot.data.joint_pos.torch.clone()
                            actual_waypoint = sim_palms(robot, mounts)
                            fk_waypoint = bridge.call("fk", joints_rad=named(current_waypoint_q[0]))["palms"]
                            adjusted_waypoint = {side: matrix.clone()
                                                 for side, matrix in (("left", waypoint_desired),
                                                                      ("right", nominal.new_tensor(ready_base["right"]))) }
                            for side in ("left", "right"):
                                adjusted_waypoint[side][:3, 3] += nominal.new_tensor(
                                    fk_waypoint[side])[:3, 3] - actual_waypoint[side][:3, 3]
                            waypoint_request = {side: matrix.tolist()
                                                for side, matrix in adjusted_waypoint.items()}
                            if waypoint_index == 10:
                                waypoint_reply = grasp_reply
                                waypoint_solver = grasp_solver_residual
                            else:
                                waypoint_seed_q = current_waypoint_q.clone()
                                if args.grasp_orientation == "p302-side-y22":
                                    waypoint_seed_q[0, arm_indices] = orientation_seed[0, arm_indices]
                                bridge.call("reset_filter", joints_rad=named(waypoint_seed_q[0]))
                                waypoint_reply = bridge.call(
                                    "solve", joints_rad=named(waypoint_seed_q[0]),
                                    palms=waypoint_request)
                                waypoint_solver = {
                                    side: errors(nominal.new_tensor(waypoint_reply["palms"][side]),
                                                 adjusted_waypoint[side]) for side in ("left", "right")
                                }
                            if max(waypoint_solver[side][0] for side in ("left", "right")) >= 0.02:
                                raise RuntimeError(f"Seed {seed}: Cartesian approach waypoint {waypoint_index}/10 "
                                                   f"fails solver gate: {waypoint_solver}")
                            waypoint_q = current_waypoint_q.clone()
                            for name, value in waypoint_reply["joints_rad"].items():
                                index = joint_index[name]
                                if not float(limits[index, 0]) <= value <= float(limits[index, 1]):
                                    raise RuntimeError(f"Seed {seed}: waypoint violates {name} limit")
                                waypoint_q[0, index] = value
                            waypoint_targets.append((fraction, adjusted_waypoint, waypoint_q))
                    for fraction, waypoint_pose, waypoint_q in waypoint_targets:
                        start_q = robot.data.joint_pos.torch.clone()
                        contact_segment = {"fraction": fraction, "contact_peak_N": 0.0,
                                           "dfx_object_peak_N": 0.0, "wrist_object_peak_N": 0.0}
                        for step in range(70 + 60):
                            alpha = min(1.0, (step + 1) / 70)
                            target = start_q.lerp(waypoint_q, alpha)
                            robot.set_joint_position_target(target)
                            set_feedforward()
                            robot.write_data_to_sim()
                            obj.write_data_to_sim()
                            sim.step(render=step % 10 == 0)
                            robot.update(dt)
                            obj.update(dt)
                            dfx_force = hand_object_contact()
                            wrist_force = wrist_object_contact()
                            force_peak, force_links = robot_contact_sample()
                            contact_segment["dfx_object_peak_N"] = max(
                                contact_segment["dfx_object_peak_N"], dfx_force)
                            contact_segment["wrist_object_peak_N"] = max(
                                contact_segment["wrist_object_peak_N"], wrist_force)
                            contact_segment["contact_peak_N"] = max(
                                contact_segment["contact_peak_N"], force_peak)
                            if force_peak > correction_peak_contact:
                                correction_peak_contact = force_peak
                                correction_contact_links = force_links
                            correction_peak_dfx_object_N = max(correction_peak_dfx_object_N, dfx_force)
                            correction_peak_wrist_object_N = max(correction_peak_wrist_object_N, wrist_force)
                            if step % 10 == 0:
                                camera_frame(object_pose_world()[:3, 3])
                        waypoint_rows.append(contact_segment)
                        if fraction < 1.0 and contact_segment["contact_peak_N"] > 0.1:
                            raise RuntimeError(f"Seed {seed}: precontact Cartesian waypoint touched object/robot: "
                                               f"{contact_segment}")
                        if fraction == 1.0:
                            grasp_q = waypoint_q
                    actual_after = sim_palms(robot, mounts)
                    measured_error = {side: errors(actual_after[side], original_grasp_base[side])
                                      for side in ("left", "right")}
                    correction_rows.append({
                        "iteration": correction + 1,
                        "solver_position_residual_m": {side: grasp_solver_residual[side][0]
                                                        for side in ("left", "right")},
                        "solver_orientation_residual_deg": {side: grasp_solver_residual[side][1]
                                                            for side in ("left", "right")},
                        "measured_position_error_m": {side: measured_error[side][0]
                                                       for side in ("left", "right")},
                        "measured_orientation_error_deg": {side: measured_error[side][1]
                                                           for side in ("left", "right")},
                        "max_arm_joint_tracking_error_rad": float((robot.data.joint_pos.torch[0, arm_indices]
                                                                    - grasp_q[0, arm_indices]).abs().max()),
                        "joint_targets_rad": named(grasp_q[0]),
                        "joint_measured_rad": named(robot.data.joint_pos.torch[0]),
                        "joint_target_margin_rad": {
                            name: float(min(grasp_q[0, joint_index[name]] - limits[joint_index[name], 0],
                                            limits[joint_index[name], 1] - grasp_q[0, joint_index[name]]))
                            for name in bridge.names
                        },
                        "robot_contact_peak_N": correction_peak_contact,
                        "robot_contact_links_at_peak": correction_contact_links,
                        "dfx_hand_object_peak_N": correction_peak_dfx_object_N,
                        "wrist_object_peak_N": correction_peak_wrist_object_N,
                        "cartesian_waypoint_contacts": waypoint_rows,
                    })
                    if max(measured_error[side][0] for side in ("left", "right")) < 0.015:
                        break
                approach_palm = palm_world("left")
                final_measured_errors = {side: errors(sim_palms(robot, mounts)[side], original_grasp_base[side])
                                         for side in ("left", "right")}
                if max(final_measured_errors[side][0] for side in ("left", "right")) >= 0.02:
                    record(type="p302_tracking_failure", seed=seed, correction_iterations=len(correction_rows),
                           correction_history=correction_rows)
                    raise RuntimeError(f"Seed {seed}: grasp Cartesian tracking remains outside 20 mm after "
                                       f"{len(correction_rows)} corrections: {final_measured_errors}")
                approach_palm = palm_world("left")
                approach_object = object_pose_world()
                sensor_matrix = contact_sensor.data.force_matrix_w.torch
                sensor_net = contact_sensor.data.net_forces_w.torch
                wrist_sensor_matrix = wrist_object_sensor.data.force_matrix_w.torch
                measured_grasp_error = final_measured_errors["left"]
                grasp_joint_error = float((robot.data.joint_pos.torch[0, arm_indices]
                                           - grasp_q[0, arm_indices]).abs().max())
                record(type="p302_approach_geometry", seed=seed,
                       palm_world_m=approach_palm[:3, 3].tolist(),
                       object_world_m=approach_object[:3, 3].tolist(),
                       palm_to_object_m=(approach_object[:3, 3] - approach_palm[:3, 3]).tolist(),
                       palm_target_world_m=grasp_world[:3, 3].tolist(),
                       achieved_position_error_m=measured_grasp_error[0],
                       achieved_orientation_error_deg=measured_grasp_error[1],
                       solver_position_residual_m={side: grasp_solver_residual[side][0]
                                                   for side in ("left", "right")},
                       solver_orientation_residual_deg={side: grasp_solver_residual[side][1]
                                                        for side in ("left", "right")},
                       orientation_position_fixed_point=orientation_setup,
                       staged_pregrasp=stage_history,
                       correction_iterations=len(correction_rows), correction_history=correction_rows,
                       max_arm_joint_tracking_error_rad=grasp_joint_error,
                       arm_joint_targets_rad={name: float(grasp_q[0, joint_index[name]])
                                              for name in bridge.names},
                       arm_joint_measured_rad={name: float(robot.data.joint_pos.torch[0, joint_index[name]])
                                               for name in bridge.names},
                       arm_joint_error_rad={name: float(robot.data.joint_pos.torch[0, joint_index[name]]
                                                         - grasp_q[0, joint_index[name]])
                                            for name in bridge.names},
                       arm_target_buffer_rad={name: float(robot.data.joint_pos_target.torch[0, joint_index[name]])
                                              for name in bridge.names},
                       arm_applied_torque_Nm={name: float(robot.data.applied_torque.torch[0, joint_index[name]])
                                              for name in bridge.names},
                       arm_effort_limit_Nm={name: float(robot.data.joint_effort_limits.torch[0, joint_index[name]])
                                            for name in bridge.names},
                       arm_stiffness_Nm_per_rad={name: float(robot.data.joint_stiffness.torch[0, joint_index[name]])
                                                 for name in bridge.names},
                       arm_damping_Nm_s_per_rad={name: float(robot.data.joint_damping.torch[0, joint_index[name]])
                                                 for name in bridge.names},
                       sensor_matrix_shape=list(sensor_matrix.shape), sensor_net_shape=list(sensor_net.shape),
                       wrist_object_sensor_shape=list(wrist_sensor_matrix.shape),
                       wrist_object_contact_N=float(wrist_sensor_matrix.norm(dim=-1).sum()),
                       gravity_source=args.gravity_source,
                       hand_filter_paths=hand_paths)
                if args.diagnostic_only:
                    print(f"P302_DIAGNOSTIC_COMPLETE seed={seed} gravity={args.gravity_source} "
                          f"position_error_m={measured_grasp_error[0]:.6f} "
                          f"joint_error_rad={grasp_joint_error:.6f}", flush=True)
                    sys.exit(0)
                close_target = robot.data.joint_pos.torch.clone()
                close_channels = drive.channels["left"]
                for channel, value in zip(close_channels, (0.7, 0.7, 0.7, 0.7, 0.32, 0.35)):
                    close_target[0, channel] = value
                drive.apply_followers(close_target)
                close_start = robot.data.joint_pos.torch.clone()
                close_contact_samples = 0
                close_peak_force = 0.0
                for step in range(300):
                    alpha = min(1.0, (step + 1) / 100)
                    target = close_start.lerp(close_target, alpha)
                    drive.apply_followers(target)
                    robot.set_joint_position_target(target)
                    set_feedforward()
                    robot.write_data_to_sim()
                    obj.write_data_to_sim()
                    sim.step(render=step % 10 == 0)
                    robot.update(dt)
                    obj.update(dt)
                    contact_force = hand_object_contact()
                    close_peak_force = max(close_peak_force, contact_force)
                    close_contact_samples += int(contact_force > 0.01)
                    if step % 10 == 0:
                        camera_frame(object_pose_world()[:3, 3])
                if close_contact_samples == 0:
                    record(type="p302_contact_failure", seed=seed, phase="close", peak_contact_force_N=close_peak_force,
                           sensor_matrix_shape=list(contact_sensor.data.force_matrix_w.torch.shape),
                           sensor_net_forces_N=contact_sensor.data.net_forces_w.torch[0].tolist(),
                           object_world_m=object_pose_world()[:3, 3].tolist(),
                           palm_world_m=palm_world("left")[:3, 3].tolist())
                    raise RuntimeError(f"Seed {seed}: no measured DFX hand/object contact while closing")

                closed_state = robot.data.joint_pos.torch.clone()
                grasp_palm_world = palm_world("left")
                object_at_grasp = object_pose_world()
                grasp_relative = torch.linalg.inv(grasp_palm_world) @ object_at_grasp
                base_world_now = pose(robot.data.body_link_pos_w.torch[0, base_i],
                                      robot.data.body_link_quat_w.torch[0, base_i])
                lift_world = palm_world("left")
                lift_world[2, 3] += 0.08
                right_world = palm_world("right")
                lift_palms = {"left": (torch.linalg.inv(base_world_now) @ lift_world).tolist(),
                              "right": (torch.linalg.inv(base_world_now) @ right_world).tolist()}
                lift_reply = bridge.call("solve", joints_rad=named(robot.data.joint_pos.torch[0]), palms=lift_palms)
                lift_target = closed_state.clone()
                for name, value in lift_reply["joints_rad"].items():
                    index = joint_index[name]
                    if not float(limits[index, 0]) <= value <= float(limits[index, 1]):
                        raise RuntimeError(f"Seed {seed}: lift IK setpoint violates {name} limit")
                    lift_target[0, index] = value
                drive.apply_followers(lift_target)
                lift_contact_samples = 0
                lift_peak_force = 0.0
                max_relative_drift = 0.0
                lift_peak_m = 0.0
                for step in range(270):
                    alpha = min(1.0, (step + 1) / 70)
                    target = closed_state.lerp(lift_target, alpha)
                    drive.apply_followers(target)
                    robot.set_joint_position_target(target)
                    set_feedforward()
                    robot.write_data_to_sim()
                    obj.write_data_to_sim()
                    sim.step(render=step % 10 == 0)
                    robot.update(dt)
                    obj.update(dt)
                    contact_force = hand_object_contact()
                    lift_peak_force = max(lift_peak_force, contact_force)
                    lift_contact_samples += int(contact_force > 0.01)
                    obj_pose = object_pose_world()
                    lift_peak_m = max(lift_peak_m, float(obj_pose[2, 3] - object_start_pos[2]))
                    relative = torch.linalg.inv(palm_world("left")) @ obj_pose
                    drift = float((relative[:3, 3] - grasp_relative[:3, 3]).norm())
                    if step >= 70:
                        max_relative_drift = max(max_relative_drift, drift)
                    if step % 10 == 0:
                        focus = sim_palms(robot, mounts)["left"][:3, 3]
                        camera.set_world_poses_from_view(focus[None] + focus.new_tensor([[0.65, -0.55, 0.35]]), focus[None])
                        camera.update(0.05, force_recompute=True)
                        writer.write(cv2.cvtColor(camera.data.output["rgb"].torch[0, ..., :3].cpu().numpy(), cv2.COLOR_RGB2BGR))
                final_lift_m = float(obj.data.root_state_w.torch[0, 2] - object_start_pos[2])
                trial_pass = (final_lift_m >= 0.06 and max_relative_drift <= 0.05
                              and close_contact_samples > 0 and lift_contact_samples > 0)
                record(type="p302_trial", seed=seed, passed=trial_pass, close_peak_contact_force_N=close_peak_force,
                       close_contact_samples=close_contact_samples, lift_peak_contact_force_N=lift_peak_force,
                       lift_contact_samples=lift_contact_samples, final_lift_m=final_lift_m,
                       peak_lift_m=lift_peak_m, max_hold_grasp_relative_drift_m=max_relative_drift,
                       grasp_position_world_m=grasp_palm_world[:3, 3].tolist(),
                       object_start_world_m=object_start_pos.tolist(),
                       object_final_world_m=obj.data.root_state_w.torch[0, :3].tolist(),
                       grasp_ik_position_residual_m=grasp_ik_error,
                       lift_ik_position_residual_m={side: errors(nominal.new_tensor(lift_reply["palms"][side]),
                                                               nominal.new_tensor(lift_palms[side]))[0]
                                                    for side in ("left", "right")})
                print(f"P302_TRIAL seed={seed} passed={int(trial_pass)} lift_m={final_lift_m:.4f} drift_m={max_relative_drift:.4f} contact_samples={close_contact_samples}/{lift_contact_samples}", flush=True)
                if not trial_pass:
                    raise RuntimeError(f"Seed {seed}: P3.02 grasp/lift/hold gate failed")
    if vision is not None:
        record(type="vision_summary", passed=vision_passes, trials=len(trials), success_rate=vision_passes / len(trials))
        print(f"VISION_RESULT pass={vision_passes}/{len(trials)}", flush=True)
    else:
        print("P301_PASS seeds=3 pregrasp_position_m<0.02 no_robot_contact=1", flush=True)
    if args.grasp_lift:
        print("P302_PASS consecutive_trials=3 lift_m>=0.06 hold_s>=1 drift_m<=0.05", flush=True)
except Exception as exc:
    print(f"P301_ERROR {type(exc).__name__} {exc!r}", flush=True)
    raise
finally:
    if writer is not None:
        writer.release()
    trace.close()
    app.close()
