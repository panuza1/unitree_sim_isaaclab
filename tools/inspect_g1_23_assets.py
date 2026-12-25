#!/usr/bin/env python3
"""Inspect upstream G1_23 and Inspire DFX URDF compatibility without mutation."""
import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import pinocchio as pin

ROOT = Path('/home/admin/Documents/jeng/xr_teleoperate/assets')
G1 = ROOT / 'g1/g1_body23.urdf'
HANDS = {side: ROOT / f'inspire_hand/inspire_hand_{side}.urdf' for side in ('left', 'right')}


def inspect(path: Path):
    tree = ET.parse(path)
    robot = tree.getroot()
    links = {x.get('name') for x in robot.findall('link')}
    joints = robot.findall('joint')
    dangling = []
    for joint in joints:
        for tag in ('parent', 'child'):
            link = joint.find(tag).get('link')
            if link not in links:
                dangling.append(f"{joint.get('name')}:{tag}:{link}")
    missing_meshes = []
    for mesh in robot.findall('.//mesh'):
        filename = mesh.get('filename')
        candidate = (path.parent / filename).resolve()
        if not candidate.exists():
            missing_meshes.append(filename)
    return robot, links, joints, dangling, missing_meshes


g1, g1_links, g1_joints, g1_dangling, g1_missing = inspect(G1)
arm = [j.get('name') for j in g1_joints if any(s in j.get('name', '') for s in ('left_', 'right_')) and any(k in j.get('name', '') for k in ('shoulder', 'elbow', 'wrist'))]
hand_reports = {}
for side, path in HANDS.items():
    _, links, joints, dangling, missing = inspect(path)
    hand_reports[side] = {
        'urdf': str(path), 'links': len(links), 'joints': len(joints),
        'revolute': sum(j.get('type') == 'revolute' for j in joints),
        'mimic': sum(j.find('mimic') is not None for j in joints),
        'dangling_joint_links': dangling, 'missing_meshes': missing,
        'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
    }
report = {
    'g1_23_urdf': str(G1), 'g1_23_links': len(g1_links), 'g1_23_joints': len(g1_joints),
    'arm_joint_names': arm, 'arm_joint_count': len(arm),
    'wrist_mounts': {
        j.get('name'): {'parent': j.find('parent').get('link'), 'child': j.find('child').get('link'), 'origin': j.find('origin').attrib}
        for j in g1_joints if j.get('name') in ('left_wrist_roll_joint', 'right_wrist_roll_joint')
    },
    'g1_dangling_joint_links': g1_dangling, 'g1_missing_meshes': g1_missing,
    'inspire_dfx_hands': hand_reports,
    'kinematic_model': {},
    'interpretation': 'Upstream G1_23 has rubber-hand wrist child links; standalone Inspire DFX URDFs exist but no composite G1_23+Inspire asset or validated mechanical mount transform was found in the active simulation assets. Six DFX channels are represented by 12 revolute URDF joints, including six mimic joints per hand. Do not claim simulated DFX compatibility until the hand is mounted and mappings/contact are validated.',
}
model = pin.buildModelFromUrdf(str(G1))
data = model.createData()
q = pin.neutral(model)
pin.forwardKinematics(model, data, q)
for name in ('left_wrist_roll_joint', 'right_wrist_roll_joint'):
    jid = model.getJointId(name)
    report['kinematic_model'][name] = {
        'joint_id': int(jid),
        'neutral_translation_m': np.asarray(data.oMi[jid].translation).tolist(),
    }
report['kinematic_model'].update({'nq': int(model.nq), 'nv': int(model.nv), 'fk': 'neutral forward kinematics completed'})
if g1_dangling or g1_missing or any(x['dangling_joint_links'] or x['missing_meshes'] for x in hand_reports.values()):
    raise SystemExit('URDF structural or mesh validation failed')
if len(arm) != 10 or any(x['revolute'] != 12 or x['mimic'] != 6 for x in hand_reports.values()):
    raise SystemExit('Unexpected G1 arm or Inspire DFX joint count')
out = Path('results/g1_23_preflight/assets.json')
out.write_text(json.dumps(report, indent=2) + '\n')
print(f'G1_23_URDF_ASSET_CHECK_PASS arms={len(arm)} hand_channels=6 mimic_joints_per_hand=6 report={out}')
