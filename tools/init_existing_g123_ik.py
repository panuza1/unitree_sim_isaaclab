#!/usr/bin/env python3
"""Initialize upstream G1_23_ArmIK in the existing tv env without writing into xr_teleoperate."""
import logging, os, sys, tempfile, types
from pathlib import Path
repo=Path('/home/admin/Documents/jeng/xr_teleoperate')
tmp=Path(tempfile.mkdtemp(prefix='g123_ik_existing_tv_'))
(tmp/'assets').symlink_to(repo/'assets',target_is_directory=True)
wd=tmp/'teleop'/'robot_control'; wd.mkdir(parents=True); os.chdir(wd)
# xr_teleoperate expects an older logging_mp.getLogger API than installed in tv.
shim=types.ModuleType('logging_mp'); shim.getLogger=logging.getLogger; sys.modules['logging_mp']=shim
sys.path.insert(0,str(repo)); sys.path.insert(0,str(repo/'teleop/robot_control'))
import pinocchio, pinocchio.casadi
from robot_arm_ik import G1_23_ArmIK
ik=G1_23_ArmIK(Unit_Test=True,Visualization=False)
print(f'G123_IK_INIT_PASS pinocchio={pinocchio.__version__} nq={ik.reduced_robot.model.nq} nv={ik.reduced_robot.model.nv} left_frame={ik.L_hand_id} right_frame={ik.R_hand_id}')
