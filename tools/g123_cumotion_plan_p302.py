#!/usr/bin/env python3
"""Plan one named-joint G1_23 arm route with installed cuMotion; no physics mutation."""
import argparse, json, time, traceback
from pathlib import Path
import numpy as np
from isaaclab.app import AppLauncher

ap=argparse.ArgumentParser(); ap.add_argument('--model-dir',type=Path,required=True); ap.add_argument('--out',type=Path,required=True); args=ap.parse_args()
args.out.parent.mkdir(parents=True,exist_ok=True)
report={'runtime':'Isaac Sim 6.1 + IsaacLab 3.0 EA','backend':'cuMotion 1.1.0a2','obstacle_frame':'pelvis local; transform from validated P3.01 root pose'}
app=AppLauncher(headless=True,enable_cameras=False,device='cuda:0').app
try:
 import omni.kit.app
 mgr=omni.kit.app.get_app().get_extension_manager(); mgr.set_extension_enabled_immediate('isaacsim.robot_motion.cumotion',True)
 import warp as wp
 from isaacsim.robot_motion.cumotion import CumotionWorldInterface, GraphBasedMotionPlanner, load_cumotion_robot
 import isaacsim.robot_motion.experimental.motion_generation as mg
 model=load_cumotion_robot(args.model_dir,urdf_filename='g123_dfx.urdf',xrdf_filename='g123_dfx.xrdf')
 report['planner_joint_names']=model.controlled_joint_names
 expected=['left_shoulder_pitch_joint','left_shoulder_roll_joint','left_shoulder_yaw_joint','left_elbow_joint','left_wrist_roll_joint']
 if model.controlled_joint_names != expected: raise RuntimeError(f'Named C-space mapping differs: {model.controlled_joint_names}')
 report['named_joint_mapping_verified']=True
 report['joint_limits_rad']=json.loads((args.model_dir/'model_report.json').read_text())['joint_limits_rad']
 # Accepted stage joint measurement from attempt41 and static reachable grasp branch from the prior IK result.
 start=np.array([1.4870728254,1.2174474001,1.0535925627,-0.3556409478,-1.2577569485],dtype=np.float64)
 goal=np.array([0.1836248122,0.5638267029,0.1281084383,0.6929472242,-0.1955628752],dtype=np.float64)
 report['start_source']='attempt41-measured-target3-x02 staged-pregrasp iteration 3 measured named joints'
 report['goal_source']='results/v3/P3.02/reachability-grid/metrics.json static feasible IK joint state; existing G1_23_ArmIK'
 report['start_rad']=start.tolist(); report['goal_rad']=goal.tolist()
 limits=report['joint_limits_rad']
 report['all_endpoint_limits_pass']=all(limits[j][0]<=v<=limits[j][1] for j,v in zip(expected,goal)) and all(limits[j][0]<=v<=limits[j][1] for j,v in zip(expected,start))
 if not report['all_endpoint_limits_pass']: raise RuntimeError('Endpoint joint limit check failed')
 # Robot pelvis at (-0.15,0,1.05) world; planner world is expressed in that fixed base frame.
 world=CumotionWorldInterface(device='cuda:0')
 sizes=wp.array([[2.47364649,0.78162599,0.595]],dtype=wp.float32,device='cuda:0')
 scales=wp.ones((1,3),dtype=wp.float32,device='cuda:0'); safety=wp.array([0.005],dtype=wp.float32,device='cuda:0')
 pos=wp.array([[0.15,0.540187,-0.5525]],dtype=wp.float32,device='cuda:0')
 quat=wp.array([[1.0,0.0,0.0,0.0]],dtype=wp.float32,device='cuda:0')
 enabled=wp.array([True],dtype=wp.bool,device='cuda:0')
 world.add_oriented_bounding_boxes(['/Planning/PackingTableTop'],centers=wp.zeros((1,3),dtype=wp.float32,device='cuda:0'),rotations=quat,half_side_lengths=wp.array([[1.236823245,0.390812995,0.2975]],dtype=wp.float32,device='cuda:0'),scales=scales,safety_tolerances=safety,poses=(pos,quat),enabled_array=enabled)
 # The experimental WorldInterface child lacks cylinders; conservatively enclose the
 # measured 36 mm x 350 mm cylinder in a same-center oriented box (circumscribed square cross-section).
 world.add_oriented_bounding_boxes(['/Planning/TargetCylinderConservativeOBB'],centers=wp.zeros((1,3),dtype=wp.float32,device='cuda:0'),rotations=quat,half_side_lengths=wp.array([[0.018,0.018,0.175]],dtype=wp.float32,device='cuda:0'),scales=scales,safety_tolerances=wp.array([0.003],dtype=wp.float32,device='cuda:0'),poses=(wp.array([[0.17,0.22,-0.081]],dtype=wp.float32,device='cuda:0'),quat),enabled_array=enabled)
 report['target_obstacle_model']='conservative OBB enclosing measured cylinder; 36 mm x 36 mm x 350 mm plus 3 mm margin'
 planner=GraphBasedMotionPlanner(model,world,tool_frame='L_hand_base_link')
 t0=time.monotonic(); path=planner.plan_to_cspace_target(start,goal); report['planning_seconds']=time.monotonic()-t0
 report['path_found']=path is not None
 if path is not None:
  waypoints=np.asarray(path.get_waypoints()); report['waypoint_count']=int(path.get_waypoints_count()); report['waypoints_rad']=waypoints.tolist()
  report['max_joint_step_rad']=float(np.max(np.abs(np.diff(waypoints,axis=0)))) if len(waypoints)>1 else 0.
 args.out.write_text(json.dumps(report,indent=2)+'\n')
 print(json.dumps(report,indent=2))
except Exception as e:
 report['error']=repr(e); report['traceback']=traceback.format_exc(); args.out.write_text(json.dumps(report,indent=2)+'\n'); raise
finally: app.close()
