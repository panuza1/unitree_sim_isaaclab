#!/usr/bin/env python3
"""Compose upstream G1_23 and RH56 DFX URDFs using the G1_23 wrist-roll EE frame."""
import json
import math
import argparse
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
G1 = Path('/home/admin/Documents/jeng/xr_teleoperate/assets/g1/g1_body23.urdf')
MOUNTS = ROOT / 'results/g1_23_integration/mount_mapping.json'
OUTDIR = ROOT / 'assets/robots/g1-23-inspire-dfx/independent-drives'
parser=argparse.ArgumentParser(); parser.add_argument('--variant',choices=('body','hand_left','hand_right','g1_left','g1_right','full'),default='full'); parser.add_argument('--out-dir',type=Path,default=OUTDIR); args=parser.parse_args()
OUT = args.out_dir / f'{args.variant}.urdf'
report = json.loads(MOUNTS.read_text())
hand_mappings = {}


def prepare_hand(hand, side):
    """Keep follower DoFs and export their source equations before removing mimic tags."""
    joints = {joint.attrib["name"]: joint for joint in hand.findall("joint")
              if joint.attrib["type"] == "revolute"}
    channels = report["dfx_joint_map"][side]["channels_0_to_5"]
    limits = {name: {key: float(joint.find("limit").attrib[key])
                     for key in ("lower", "upper", "velocity", "effort")}
              for name, joint in joints.items()}
    followers = {}
    for name, joint in joints.items():
        mimic = joint.find("mimic")
        if mimic is None:
            continue
        leader = mimic.attrib["joint"]
        ratio = float(mimic.get("multiplier", "1"))
        offset = float(mimic.get("offset", "0"))
        if leader not in channels or not math.isfinite(ratio) or ratio == 0 or not math.isfinite(offset):
            raise ValueError(f"Invalid or unsupported DFX relation on {name}")
        endpoints = [ratio * limits[leader][key] + offset for key in ("lower", "upper")]
        if min(endpoints) < limits[name]["lower"] - 1e-6 or max(endpoints) > limits[name]["upper"] + 1e-6:
            raise ValueError(f"Follower limits incompatible with full leader range: {name}")
        followers[name] = {"leader": leader, "multiplier": ratio, "offset_rad": offset}
        joint.remove(mimic)
    if len(channels) != 6 or len(followers) != 6 or set(joints) - set(followers) != set(channels):
        raise ValueError(f"Expected six independent masters and six followers on {side}")
    hand_mappings[side] = {"channels": channels, "followers": followers, "source_limits": limits}

# G1_23 has no wrist pitch/yaw links. Use the frame authored by its existing
# upstream G1_23_ArmIK: a 0.20 m +X translation from each wrist_roll_joint.
# This is an IK/TCP convention, not a verified mechanical DFX flange offset.
mounts = {
    'left': {'xyz_m': [0.20, 0.0, 0.0], 'rpy_rad': [0.0, 0.0, 0.0]},
    'right': {'xyz_m': [0.20, 0.0, 0.0], 'rpy_rad': [0.0, 0.0, 0.0]},
}
if args.variant.startswith('hand_'):
    side=args.variant.split('_')[1]
    base=ET.parse(f'/home/admin/Documents/jeng/xr_teleoperate/assets/inspire_hand/inspire_hand_{side}.urdf').getroot()
    prepare_hand(base, side)
    for mesh in base.findall('.//mesh'):
        mesh.set('filename', str((Path('/home/admin/Documents/jeng/xr_teleoperate/assets/inspire_hand') / mesh.get('filename')).resolve()))
else:
    base = ET.parse(G1).getroot()
base.set('name', f'g1_23_inspire_dfx_{args.variant}')
existing_links = {x.get('name') for x in base.findall('link')}
existing_joints = {x.get('name') for x in base.findall('joint')}

# The G1_23 wrist-roll links include the old rubber-hand shell. Keep their
# inertial and wrist-roll joints, removing only the obsolete shell geometry.
mounted_sides={'g1_left':['left'],'g1_right':['right'],'full':['left','right']}.get(args.variant,[])
for side in mounted_sides:
    wrist_link = base.find(f"link[@name='{side}_wrist_roll_rubber_hand']")
    if wrist_link is None:
        raise RuntimeError(f'missing G1_23 {side} wrist-roll child')
    for tag in ('visual', 'collision'):
        for node in wrist_link.findall(tag):
            wrist_link.remove(node)

for side, prefix in (('left', 'L'), ('right', 'R')):
    if side not in mounted_sides: continue
    hand_path = Path(f'/home/admin/Documents/jeng/xr_teleoperate/assets/inspire_hand/inspire_hand_{side}.urdf')
    hand = ET.parse(hand_path).getroot()
    prepare_hand(hand, side)
    for mesh in hand.findall('.//mesh'):
        mesh.set('filename', str((hand_path.parent / mesh.get('filename')).resolve()))
    for link in hand.findall('link'):
        if link.get('name') in existing_links:
            raise RuntimeError(f'link collision: {link.get("name")}')
        base.append(link)
        existing_links.add(link.get('name'))
    for joint in hand.findall('joint'):
        if joint.get('name') in existing_joints:
            raise RuntimeError(f'joint collision: {joint.get("name")}')
        base.append(joint)
        existing_joints.add(joint.get('name'))
    m = mounts[side]
    mount = ET.Element('joint', {'name': f'{side}_inspire_dfx_mount', 'type': 'fixed'})
    ET.SubElement(mount, 'parent', {'link': f'{side}_wrist_roll_rubber_hand'})
    ET.SubElement(mount, 'child', {'link': f'{prefix}_hand_base_link'})
    ET.SubElement(mount, 'origin', {'xyz': ' '.join(f'{x:.12g}' for x in m['xyz_m']), 'rpy': ' '.join(f'{x:.12g}' for x in m['rpy_rad'])})
    base.append(mount)

OUT.parent.mkdir(parents=True, exist_ok=True)
ET.indent(base, space='  ')
ET.ElementTree(base).write(OUT, encoding='utf-8', xml_declaration=True)
metadata = {
    'variant': args.variant,
    'mount_source': 'xr_teleoperate G1_23_ArmIK wrist_roll_joint SE3 translation [0.20, 0, 0]',
    'mounts': {side: mounts[side] for side in mounted_sides},
    'drive_representation': 'independent_revolute_drives',
    'hands': hand_mappings,
    'hardware_mount_verified': False,
    'dfx_joint_mapping_source': str(MOUNTS),
}
OUT.with_suffix('.mounts.json').write_text(json.dumps(metadata, indent=2) + '\n')
print(f'G1_23_DFX_VARIANT_BUILT variant={args.variant} links={len(base.findall("link"))} joints={len(base.findall("joint"))} hardware_mount_verified=0 path={OUT}')
