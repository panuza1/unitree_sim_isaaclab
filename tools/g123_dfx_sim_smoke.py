#!/usr/bin/env python3
"""Finite Isaac Sim 6.1 physics smoke for the generated G1_23 + RH56 DFX USD."""
import argparse
import json
import random
from pathlib import Path
import torch
from isaaclab.app import AppLauncher

p=argparse.ArgumentParser(); p.add_argument('--steps',type=int,default=120); p.add_argument('--hand-smoke',action='store_true'); p.add_argument('--usd',type=Path,default=Path(__file__).resolve().parents[1]/'assets/robots/g1-23-inspire-dfx/g1_23_with_inspire_dfx_merged.usd/g1_23_with_inspire_dfx/g1_23_with_inspire_dfx.usda'); p.add_argument('--label',default='g1_23_dfx'); p.add_argument('--dt',type=float,default=0.005); p.add_argument('--gravity',type=float,default=-9.81); p.add_argument('--hand-margin',type=float,default=0.0); p.add_argument('--effort-limit',type=float,default=None); p.add_argument("--coupling-probe", choices=("authored", "physx", "uncoupled", "mapped")); p.add_argument("--probe-settle", type=int, default=0); p.add_argument('--drive-manifest',type=Path); p.add_argument('--ik-frames',action='store_true'); p.add_argument('--ik-track',action='store_true'); p.add_argument('--arm-stiffness',type=float); p.add_argument('--gravity-compensation',action='store_true'); p.add_argument('--gravity-source',choices=('isaaclab','pinocchio')); p.add_argument('--dfx-cycles',type=int,default=0); p.add_argument('--contact-probe',nargs='?',const='aimed',choices=('control','legacy','aimed')); p.add_argument('--video',type=Path); p.add_argument('--trace',type=Path); p.add_argument('--velocity-limit-sim',type=float); p.add_argument('--drive-damping',type=float,default=4.0); p.add_argument('--seed',type=int,default=0); p.add_argument('--fixture-action',type=Path); args=p.parse_args()
random.seed(args.seed)
torch.manual_seed(args.seed)
trace = args.trace.open("w", buffering=1) if args.trace else None

def record(**values):
 if trace:
  print(json.dumps(values, default=str), file=trace)

def values(tensor):
 return getattr(tensor, "torch", tensor).detach().cpu().tolist()
app=AppLauncher(headless=True,enable_cameras=bool(args.video),device='cuda:0').app
writer = None
fixture_bridge = None
try:
 print('MARKER app_started',flush=True)
 import isaaclab.sim as sim_utils
 from isaaclab.actuators import ImplicitActuatorCfg
 from isaaclab.assets import Articulation, ArticulationCfg
 from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg
 from isaaclab.sim import SimulationCfg, SimulationContext
 sim=SimulationContext(SimulationCfg(dt=args.dt,gravity=(0.0,0.0,args.gravity),device='cuda:0',enable_scene_query_support=bool(args.contact_probe)))
 print(f'PHYSICS_BACKEND class={type(sim.physics_sim_view).__name__ if getattr(sim,"physics_sim_view",None) is not None else "PhysX_default"} dt={sim.get_physics_dt():.6f} gravity_z={args.gravity:g} solver_pos=8 solver_vel=4 self_collision=off actuator_stiffness_default=80_Nm_per_rad arm_stiffness_override={args.arm_stiffness} actuator_damping={args.drive_damping:g}_Nm_s_per_rad',flush=True)
 print('MARKER sim_created',flush=True)
 sim_utils.GroundPlaneCfg().func('/World/Ground',sim_utils.GroundPlaneCfg())
 print('MARKER ground_spawned',flush=True)
 cfg=ArticulationCfg(prim_path='/World/Robot',spawn=UsdFileCfg(usd_path=str(args.usd),activate_contact_sensors=args.ik_track,articulation_props=sim_utils.ArticulationRootPropertiesCfg(enabled_self_collisions=False,solver_position_iteration_count=8,solver_velocity_iteration_count=4)),init_state=ArticulationCfg.InitialStateCfg(pos=(-0.15,0.0,1.05) if args.ik_track or args.fixture_action else (-0.15,0.0,0.76),rot=(0.0,0.0,0.0,1.0) if args.ik_track or args.fixture_action else (0.7071,0.0,0.0,0.7071)),actuators={'all':ImplicitActuatorCfg(joint_names_expr=['.*'],stiffness=80.0,damping=args.drive_damping,effort_limit=args.effort_limit,velocity_limit_sim=args.velocity_limit_sim)})
 robot=Articulation(cfg)
 print('MARKER articulation_created',flush=True)
 if args.video:
  import cv2
  from isaaclab.sensors import Camera, CameraCfg
  light = sim_utils.DomeLightCfg(intensity=2500.0)
  light.func('/World/VideoLight', light)
  camera = Camera(CameraCfg(prim_path='/World/CycleCamera', width=800, height=600,
                            data_types=['rgb'], spawn=sim_utils.PinholeCameraCfg(focal_length=24.0)))
  writer = cv2.VideoWriter(str(args.video), cv2.CAP_OPENCV_MJPEG, cv2.VideoWriter_fourcc(*'MJPG'), 20, (800, 600))
  if not writer.isOpened():
   raise RuntimeError('Cannot open DFX video output')

 contact = None
 if args.contact_probe:
  import omni.usd
  from tools.dfx_contact_probe import DfxContactProbe
  contact = DfxContactProbe(omni.usd.get_context().get_stage(), sim_utils, record, args.contact_probe)
 if args.coupling_probe:
  import omni.usd
  from tools.dfx_coupling_probe import configure, targets
  followers = configure(omni.usd.get_context().get_stage(), args.coupling_probe, record)
 sim.reset()
 print('MARKER sim_reset',flush=True)
 names=list(robot.data.joint_names)
 if args.arm_stiffness is not None:
  if not args.ik_track:
   raise ValueError('--arm-stiffness is restricted to the P2.05 IK tracking fixture')
  arm_names = [f'{side}_{joint}_joint' for side in ('left','right') for joint in
               ('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow','wrist_roll')]
  arm_indices = [names.index(name) for name in arm_names]
  robot.write_joint_stiffness_to_sim_index(stiffness=float(args.arm_stiffness), joint_ids=arm_indices)
  record(type='arm_stiffness_override', joint_names=arm_names, stiffness_nm_per_rad=float(args.arm_stiffness),
         damping_unchanged_nm_s_per_rad=args.drive_damping, gravity_unchanged_z=args.gravity,
         effort_limits_unchanged=True, hand_actuators_unchanged=True)
 if (args.gravity_compensation or args.gravity_source) and not args.ik_track:
  raise ValueError('--gravity-compensation is restricted to the P2.05 IK tracking fixture')
 gravity_source = args.gravity_source or ('isaaclab' if args.gravity_compensation else 'none')
 drive_mapping = None
 if args.drive_manifest:
  import omni.usd
  from pxr import Usd, UsdPhysics
  from tools.dfx_drive_mapping import DfxDriveMapping
  drive_mapping = DfxDriveMapping(args.drive_manifest, names)
  joints = {
   prim.GetName(): prim
   for prim in Usd.PrimRange(omni.usd.get_context().get_stage().GetPrimAtPath("/World/Robot"),
                             Usd.TraverseInstanceProxies())
   if prim.IsA(UsdPhysics.RevoluteJoint)
  }
  for index in drive_mapping.source_limits:
   prim = joints[names[index]]
   if any("Mimic" in item for item in prim.GetAppliedSchemas()):
    raise RuntimeError(f"Unexpected hard mimic on {names[index]}")
  record(type="independent_drive_manifest", manifest=str(args.drive_manifest),
         channels=drive_mapping.channels, followers=drive_mapping.followers,
         source_limits=drive_mapping.source_limits)

 record(type="configuration", dt=args.dt, backend="PhysX", gravity_z=args.gravity,
        position_iterations=8, velocity_iterations=4, self_collision=False,
        seed=args.seed, joint_names=names, root_link=robot.data.body_names[0],
        units={"position":"rad", "velocity":"rad/s", "applied_torque":"N m",
               "root_position":"m", "root_velocity":"m/s and rad/s",
               "stiffness":"N m/rad", "damping":"N m s/rad"},
        effort_semantics="IsaacLab actuator estimate, not measured constraint effort",
        effective={field: values(getattr(robot.data, field)) for field in
                   ("joint_stiffness", "joint_damping", "joint_armature",
                    "joint_pos_limits", "joint_vel_limits", "joint_effort_limits")})
 init_target=robot.data.default_joint_pos.clone()
 if args.hand_margin:
  for i,n in enumerate(names):
   if n.startswith(('L_','R_')): init_target[:,i]=args.hand_margin
 if drive_mapping:
  for index, source in drive_mapping.source_limits.items():
   actual = values(robot.data.joint_pos_limits[0][index])
   if max(abs(actual[i] - source[key]) for i, key in enumerate(("lower", "upper"))) > 1e-5:
    raise RuntimeError(f"Source position limits differ on {names[index]}: {actual}")
  drive_mapping.apply_followers(init_target)
 if args.ik_frames:
  import omni.usd
  from tools.g123_ik_validation import validate
  validate(robot, omni.usd.get_context().get_stage(), init_target, record)
 fixture_target = None
 if args.fixture_action:
  if not drive_mapping or args.coupling_probe or args.dfx_cycles or args.contact_probe or args.ik_track:
   raise ValueError("Fixture action requires the DFX manifest and an independent run")
  from tools.learning.sim_action import fixture_target as load_fixture_target
  from tools.learning.data import NAMES
  fixture_arms = [names.index(name) for name in NAMES[:10]]
  fixture_fingers = list(drive_mapping.source_limits)
  from tools.g123_ik_bridge import G123IkBridge
  fixture_bridge = G123IkBridge(lambda **_: None).__enter__()
  if fixture_bridge.names != NAMES[:10]:
   raise ValueError("Arm order differs from Pinocchio worker")
  fixture_target = load_fixture_target(args.fixture_action, robot, drive_mapping, init_target)
  record(type="policy_fixture_target", target=values(fixture_target))
 robot.set_joint_position_target(init_target)
 history=[]
 limits=robot.data.joint_pos_limits[0]
 first_limit_reported=False
 cycle_test = None
 if args.dfx_cycles:
  if drive_mapping is None:
   raise ValueError('--dfx-cycles requires --drive-manifest')
  from tools.dfx_cycle_validation import DfxCycleValidation
  cycle_test = DfxCycleValidation(drive_mapping, init_target, args.dfx_cycles, record)
 if args.video and not contact:
  camera.set_world_poses_from_view(
   torch.tensor([[1.0, -0.8, 1.45]], device=init_target.device),
   torch.tensor([[-0.15, 0.0, 1.0]], device=init_target.device))

 tensor_names=('joint_pos','joint_vel','applied_torque','root_pos_w','root_quat_w','root_vel_w')
 if trace:
  record(type="initial", target=values(init_target),
         **{name: values(getattr(robot.data,name)) for name in tensor_names})
 peak_velocity = torch.zeros(len(names), device=init_target.device)
 peak_overshoot = torch.zeros_like(peak_velocity)
 for step in range(args.steps + (cycle_test.steps if cycle_test else 0)):
  moving = cycle_test is not None and step >= args.steps
  command = None
  if fixture_target is not None:
   command = init_target.lerp(fixture_target, max(0., min(1., (step-200)*args.dt/4.0)))
   robot.set_joint_position_target(command)
   measured = robot.data.joint_pos.torch[0, fixture_arms].tolist()
   gravity = fixture_bridge.call("gravity", joints_rad=dict(zip(fixture_bridge.names, measured)))
   effort = init_target.new_tensor([[gravity["gravity_effort_nm"][name] for name in fixture_bridge.names]])
   robot.actuators.target_command.set_effort_index(value=effort, joint_ids=fixture_arms)
  if moving:
   label, command, checkpoint = cycle_test.target(step - args.steps)
   robot.set_joint_position_target(command)
  capture = bool(args.video and (
   (moving and (step - args.steps) % 10 == 0) or (contact and step < 200 and step % 5 == 0)))
  if args.coupling_probe:
   command = targets(init_target, names, followers, step, args.probe_settle, args.coupling_probe)
   robot.set_joint_position_target(command)
  if contact:
   contact.step = step + 1
  robot.write_data_to_sim()
  sim.step(render=capture if args.video else True)
  robot.update(sim.get_physics_dt())
  if contact:
   contact.update(robot, sim.get_physics_dt())
  if capture and contact:
   index = robot.data.body_names.index("L_middle_intermediate")
   focus = robot.data.body_link_pos_w.torch[:, index]
   camera.set_world_poses_from_view(focus + focus.new_tensor([[0.24, -0.26, 0.18]]), focus)
  if capture:
   camera.update(0.05, force_recompute=True)
   rgb = camera.data.output['rgb']
   rgb = getattr(rgb, 'torch', rgb)[0, ..., :3].cpu().numpy()
   writer.write(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
  states={n:getattr(robot.data,n,None) for n in tensor_names}
  delta=torch.maximum(limits[:,0]-states['joint_pos'][0],states['joint_pos'][0]-limits[:,1])
  peak_overshoot = torch.maximum(peak_overshoot, torch.nan_to_num(delta, nan=0.0))
  speed = states['joint_vel'][0].abs()
  peak_velocity = torch.maximum(peak_velocity, torch.where(torch.isfinite(speed), speed, 0.0))
  if trace:
   record(type="step", step=step+1, target=values(command) if command is not None else None,
          **{name: values(tensor) for name,tensor in states.items() if tensor is not None})
  if bool((delta > 1e-3).any()) and not first_limit_reported:
   idx=int(torch.argmax(delta).item())
   print(f'FIRST_LIMIT_VIOLATION label={args.label} step={step+1} joint={names[idx]} q={float(states["joint_pos"][0,idx]):.9g} limits={limits[idx].tolist()} overshoot={float(delta[idx]):.9g}',flush=True)
   first_limit_reported=True
  bad=[]
  for n,t in states.items():
   if t is not None and not bool(torch.isfinite(t).all()):
    flat=torch.nonzero(~torch.isfinite(t),as_tuple=False)[0].tolist()
    j=flat[-1] if n.startswith('joint_') or n=='applied_torque' else None
    bad.append((n,flat,names[j] if j is not None and j<len(names) else robot.data.body_names[0]))
  if bad:
   print(f'FIRST_NONFINITE label={args.label} step={step+1} bad={bad}',flush=True)
   for prev in history[-3:]: print('PRECEDING',prev,flush=True)
   record(type="result", finite=False, step=step+1, first_bad=bad,
          peak_velocity_rad_s=values(peak_velocity), peak_overshoot_rad=values(peak_overshoot))
   raise RuntimeError(f'first non-finite tensors={bad}')
  if moving and checkpoint:
   cycle_test.evaluate(label, states['joint_pos'][0], command[0])
  pi=int(torch.argmax(torch.abs(states['joint_pos'][0])).item()); vi=int(torch.argmax(torch.abs(states['joint_vel'][0])).item())
  history.append({'step':step+1,'max_abs_pos':float(torch.max(torch.abs(states['joint_pos'])).item()),'pos_joint':names[pi],'pos_value':float(states['joint_pos'][0,pi]),'max_abs_vel':float(torch.max(torch.abs(states['joint_vel'])).item()),'vel_joint':names[vi],'vel_value':float(states['joint_vel'][0,vi]),'max_abs_effort':float(torch.max(torch.abs(states['applied_torque'])).item()) if states['applied_torque'] is not None else None,'root_pos':states['root_pos_w'][0].tolist()})
 if args.hand_smoke:
  hand_names=[n for n in names if n.startswith(('L_','R_'))]
  masters=[n for n in hand_names if any(k in n for k in ('thumb_proximal_yaw','thumb_proximal_pitch','index_proximal','middle_proximal','ring_proximal','pinky_proximal'))]
  limits=robot.data.joint_pos_limits[0]
  current=robot.data.joint_pos.clone()
  def send_hand(opening):
   target=current.clone()
   for n in hand_names:
    i=names.index(n); lo=float(limits[i,0]); hi=float(limits[i,1])
    target[0,i]=lo if opening else hi
   robot.set_joint_position_target(target)
   for _ in range(60):
    robot.write_data_to_sim(); sim.step(); robot.update(sim.get_physics_dt())
   if not bool(torch.isfinite(robot.data.joint_pos).all()):
    bad=[names[i] for i,v in enumerate(robot.data.joint_pos[0]) if not bool(torch.isfinite(v))]
    raise RuntimeError(f'non-finite joint state after hand command opening={opening}: {bad}')
   return robot.data.joint_pos[0].clone()
  opened=send_hand(True)
  closed=send_hand(False)
  reopened=send_hand(True)
  idx=torch.tensor([names.index(n) for n in masters],device=opened.device)
  opening_motion=float(torch.max(torch.abs(opened[idx]-current[0,idx])))
  closing_motion=float(torch.max(torch.abs(closed[idx]-opened[idx])))
  reopening_error=float(torch.max(torch.abs(reopened[idx]-opened[idx])))
 q=robot.data.joint_pos
 if not bool(torch.isfinite(q).all()): raise RuntimeError('non-finite articulation state')
 if args.hand_smoke and (opening_motion < 0.05 or closing_motion < 0.05 or reopening_error > 0.05): raise RuntimeError(f'hand smoke failed open={opening_motion} close={closing_motion} reopen_error={reopening_error}')
 suffix=f' open_motion_rad={opening_motion:.4f} close_motion_rad={closing_motion:.4f} reopen_error_rad={reopening_error:.4f}' if args.hand_smoke else ''
 vmax=float(torch.max(torch.abs(robot.data.joint_vel)).item())
 print(f'ARTICULATION_PHYSICS_PASS label={args.label} steps={args.steps} joints={len(names)} finite=1 max_joint_velocity={vmax:.6f}{suffix}')
 record(type="result", finite=True, step=step + 1,
        peak_velocity_rad_s=values(peak_velocity), peak_overshoot_rad=values(peak_overshoot))
 if fixture_target is not None:
  error = (robot.data.joint_pos.torch[0] - fixture_target[0]).abs()
  arm_error = float(error[fixture_arms].max())
  finger_error = float(error[fixture_fingers].max())
  record(type="policy_fixture_result", max_arm_error_rad=arm_error, max_finger_error_rad=finger_error)
  print(f"FIXTURE_TRACKING arm={arm_error:.6f} rad finger={finger_error:.6f} rad", flush=True)
  if arm_error >= 0.015 or finger_error > 0.03:
   raise RuntimeError("Fixture command tracking failed")
 if contact:
  contact.evaluate()
 if drive_mapping:
  speed_limits = robot.data.joint_vel_limits[0].clone()
  for index, source in drive_mapping.source_limits.items():
   speed_limits[index] = source["velocity"]
  overshoot = float(peak_overshoot.max())
  speed_excess = float((peak_velocity - speed_limits).max())
  record(type="qualification", steps=args.steps, peak_position_overshoot_rad=overshoot,
         peak_velocity_rad_s=float(peak_velocity.max()), peak_velocity_excess_rad_s=speed_excess,
         maximum_overshoot_joint=names[int(peak_overshoot.argmax())],
         maximum_velocity_excess_joint=names[int((peak_velocity-speed_limits).argmax())])
  if args.steps < 2000 or overshoot > 0.001 or speed_excess > 0.01:
   raise RuntimeError(f"DFX stability gate failed: overshoot={overshoot:g} speed_excess={speed_excess:g}")
  print(f"DFX_QUALIFICATION_PASS label={args.label} steps={args.steps} overshoot_rad={overshoot:g} speed_excess_rad_s={speed_excess:g}")
 if cycle_test:
  print(f'DFX_CYCLE_PASS cycles={args.dfx_cycles} checkpoints={len(cycle_test.checks)}')
 if args.ik_track:
  import omni.usd
  from tools.g123_ik_validation import track
  def track_frame(focus):
   camera.set_world_poses_from_view(focus[None] + focus.new_tensor([[0.65, -0.55, 0.35]]), focus[None])
   camera.update(0.05, force_recompute=True)
   rgb = camera.data.output['rgb']
   writer.write(cv2.cvtColor(getattr(rgb, 'torch', rgb)[0, ..., :3].cpu().numpy(), cv2.COLOR_RGB2BGR))
  track(robot, sim, omni.usd.get_context().get_stage(), init_target, record,
        track_frame if writer else None, gravity_source=gravity_source)
 print('JOINT_NAMES',','.join(names))
except BaseException as exc:
 print(f'MARKER error {type(exc).__name__} {exc!r}',flush=True)
 raise
finally:
 if fixture_bridge:
  fixture_bridge.__exit__(None, None, None)
 if writer:
  writer.release()
 if trace:
  trace.close()
 app.close()
