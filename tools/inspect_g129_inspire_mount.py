#!/usr/bin/env python3
"""Extract RH56 mount transforms and motor mapping from the preserved G1_29 Inspire USD/URDF."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics, Usd

root = Path('/home/admin/Documents/jeng/humanoid-vla')
usd_path = root / 'assets/robots/g1-29dof-inspire-base-fix-usd/g1_29dof_with_inspire_rev_1_0.usd'
stage = Usd.Stage.Open(str(usd_path))
cache = UsdGeom.XformCache(Usd.TimeCode.Default())
report = {'source_usd': str(usd_path), 'mounts': {}, 'dfx_joint_map': {}}
for side, prefix in (('left', 'L'), ('right', 'R')):
    base = '/g1_29dof_with_hand_rev_1_0/'
    wrist = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(base + side + '_wrist_roll_link'))
    palm = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(base + side + '_hand_base_link'))
    relative = palm * wrist.GetInverse()
    rot = np.asarray([[relative[i][j] for j in range(3)] for i in range(3)], dtype=float)
    # USD/Gf uses row-vector matrices; transpose into the URDF column-vector convention.
    rot = rot.T
    sy = (rot[0, 0] ** 2 + rot[1, 0] ** 2) ** 0.5
    rpy = [np.arctan2(rot[2, 1], rot[2, 2]), np.arctan2(-rot[2, 0], sy), np.arctan2(rot[1, 0], rot[0, 0])]
    translation = [float(relative[3][i]) for i in range(3)]
    report['mounts'][side] = {'parent_prim': base + side + '_wrist_roll_link', 'child_prim': base + side + '_hand_base_link', 'xyz_m': translation, 'rpy_rad': [float(x) for x in rpy]}
    hand_file = Path('/home/admin/Documents/jeng/xr_teleoperate/assets/inspire_hand/inspire_hand_' + side + '.urdf')
    hand = ET.parse(hand_file).getroot()
    # Exact order from xr_teleoperate/teleop/robot_control/hand_retargeting.py
    # and its Unitree DFX "Joint Motor Sequence" mapping.
    masters = [f'{prefix}_pinky_proximal_joint', f'{prefix}_ring_proximal_joint', f'{prefix}_middle_proximal_joint', f'{prefix}_index_proximal_joint', f'{prefix}_thumb_proximal_pitch_joint', f'{prefix}_thumb_proximal_yaw_joint']
    report['dfx_joint_map'][side] = {'channels_0_to_5': masters, 'mimic': {j.get('name'): j.find('mimic').get('joint') for j in hand.findall('joint') if j.find('mimic') is not None}}
    joint = stage.GetPrimAtPath(base + 'joints/' + side + '_hand_palm_joint')
    fixed = UsdPhysics.FixedJoint(joint)
    report['mounts'][side]['usd_fixed_joint'] = {
        'body0': str(fixed.GetBody0Rel().GetTargets()[0]), 'body1': str(fixed.GetBody1Rel().GetTargets()[0]),
        'local_pos0': [float(x) for x in fixed.GetLocalPos0Attr().Get()], 'local_rot0_wxyz': [float(fixed.GetLocalRot0Attr().Get().GetReal())] + [float(x) for x in fixed.GetLocalRot0Attr().Get().GetImaginary()],
    }
report['source_comparison'] = 'Measured wrist-roll-to-hand-base transform from existing G1_29 Inspire USD at authored neutral pose; reused for G1_23 adapter. Confirm physical G1_23 RH56 mount against authoritative robot drawing or calibrated asset before contact-enabled grasp.'
out = root / 'results/g1_23_integration/mount_mapping.json'
out.write_text(json.dumps(report, indent=2) + '\n')
print('G129_INSPIRE_MOUNT_EXTRACTION_PASS', out)
