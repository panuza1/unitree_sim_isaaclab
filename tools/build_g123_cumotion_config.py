#!/usr/bin/env python3
"""Build a cuMotion XRDF from the validated G1_23+DFX URDF without changing source assets."""
import argparse
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh
import yaml
from scipy.spatial.transform import Rotation

PROJECT = Path(__file__).resolve().parents[1]
URDF = PROJECT / "assets/robots/g1-23-inspire-dfx/independent-drives/full.urdf"
G1_ASSETS = PROJECT.parent / "xr_teleoperate/assets/g1"
ARM_JOINTS = [f"left_{name}_joint" for name in (
    "shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll")]
FINGER_LINK_PREFIXES = ("L_", "R_")


def collision_shapes(root):
    rows = {}
    for link in root.findall("link"):
        output = []
        for collision in link.findall("collision"):
            origin = collision.find("origin")
            xyz = np.array([float(x) for x in (origin.get("xyz", "0 0 0") if origin is not None else "0 0 0").split()])
            rpy = [float(x) for x in (origin.get("rpy", "0 0 0") if origin is not None else "0 0 0").split()]
            rot = Rotation.from_euler("xyz", rpy).as_matrix()
            geometry = collision.find("geometry")
            mesh_node = geometry.find("mesh")
            if mesh_node is not None:
                raw = mesh_node.get("filename")
                mesh_path = Path(raw)
                if not mesh_path.is_absolute():
                    # Composite generator keeps G1 relative paths and writes Inspire paths as absolute.
                    candidates = [G1_ASSETS / mesh_path]
                    mesh_path = next((p for p in candidates if p.is_file()), candidates[0])
                if not mesh_path.is_file():
                    raise FileNotFoundError(f"Collision mesh missing: {raw} for {link.get('name')}")
                mesh = trimesh.load(mesh_path, force="mesh", process=False)
                scale = np.array([float(x) for x in mesh_node.get("scale", "1 1 1").split()])
                vertices = np.asarray(mesh.vertices) * scale
                center = (vertices.min(axis=0) + vertices.max(axis=0)) * 0.5
                radius = float(np.linalg.norm(vertices - center, axis=1).max()) + 0.003
                output.append({"center": (xyz + rot @ center).tolist(), "radius": radius,
                               "kind": "mesh", "source": str(mesh_path)})
                mesh_node.set("filename", str(mesh_path))
            else:
                shape = next(iter(geometry))
                if shape.tag == "sphere":
                    radius = float(shape.get("radius"))
                elif shape.tag == "box":
                    size = np.array([float(x) for x in shape.get("size").split()])
                    radius = float(np.linalg.norm(size * 0.5))
                elif shape.tag == "cylinder":
                    radius = math.hypot(float(shape.get("radius")), float(shape.get("length")) * 0.5)
                else:
                    raise ValueError(f"Unsupported collision primitive {shape.tag} on {link.get('name')}")
                output.append({"center": xyz.tolist(), "radius": radius + 0.003,
                               "kind": shape.tag, "source": None})
        if output:
            rows[link.get("name")] = output
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(URDF)
    root = tree.getroot()
    shapes = collision_shapes(root)
    urdf_path = args.out / "g123_dfx.urdf"
    tree.write(urdf_path, encoding="utf-8", xml_declaration=True)
    joints = [j for j in root.findall("joint") if j.get("type") in ("revolute", "continuous", "prismatic")]
    joint_names = [j.get("name") for j in joints]
    missing = sorted(set(ARM_JOINTS) - set(joint_names))
    if missing:
        raise ValueError(f"Planned joints absent from validated URDF: {missing}")
    limits = {j.get("name"): [float(j.find("limit").get("lower", "-3.14159")),
                              float(j.find("limit").get("upper", "3.14159"))]
              for j in joints if j.get("type") in ("revolute", "prismatic") and j.find("limit") is not None}
    defaults = {name: 0.0 for name in joint_names}
    # Validated scene starts with open hand masters and their URDF-derived follower targets at zero.
    # All non-planned DoFs remain locked to this declared nominal state during planning.
    pairs = {}
    parent = {}
    for j in root.findall("joint"):
        par = j.find("parent").get("link"); child = j.find("child").get("link")
        parent[child] = par
        pairs.setdefault(par, []).append(child)
    links = list(shapes)
    ignore = {}
    for i, a in enumerate(links):
        for b in links[i+1:]:
            def ancestor_depth(link):
                depths = {link: 0}; cur = link; depth = 0
                while cur in parent:
                    cur = parent[cur]; depth += 1; depths[cur] = depth
                return depths
            ancestor_a, ancestor_b = ancestor_depth(a), ancestor_depth(b)
            common = set(ancestor_a) & set(ancestor_b)
            distance = min(ancestor_a[x] + ancestor_b[x] for x in common) if common else 999
            if distance <= 2:
                ignore.setdefault(a, []).append(b)
    spheres_all = {link: [{"center": [round(float(v), 7) for v in row["center"]],
                           "radius": round(float(row["radius"]), 7)} for row in rows]
                   for link, rows in shapes.items()}
    # Fingers can make their intended terminal contact with the grasped cylinder; their
    # spheres remain in self-collision but are omitted from world-obstacle collision only.
    spheres_world = {link: rows for link, rows in spheres_all.items()
                     if not (link.startswith(FINGER_LINK_PREFIXES) and not link.endswith("hand_base_link"))}
    cspace = {"joint_names": ARM_JOINTS, "acceleration_limits": [8.0] * 5, "jerk_limits": [80.0] * 5}
    cfg = {
        "format": "xrdf", "format_version": 2.0,
        "default_joint_positions": defaults,
        "cspace": cspace,
        "tool_frames": ["L_hand_base_link"],
        "world_collision": {"geometry": "g123_world"},
        "self_collision": {"geometry": "g123_self", "ignore": ignore},
        "geometry": {"g123_world": {"spheres": spheres_world}, "g123_self": {"spheres": spheres_all}},
    }
    xrdf_path = args.out / "g123_dfx.xrdf"
    xrdf_path.write_text(yaml.safe_dump(cfg, sort_keys=False))
    metadata = {"source_urdf": str(URDF), "planning_urdf": str(urdf_path), "xrdf": str(xrdf_path),
                "source_mesh_count": sum(row["kind"] == "mesh" for rows in shapes.values() for row in rows),
                "collision_shape_count": sum(map(len, shapes.values())),
                "collision_links": len(shapes), "self_sphere_count": sum(map(len, spheres_all.values())),
                "world_sphere_count": sum(map(len, spheres_world.values())),
                "planned_joints": ARM_JOINTS, "joint_limits_rad": {n: limits[n] for n in ARM_JOINTS},
                "locked_joint_count": len(joint_names) - len(ARM_JOINTS),
                "intentional_world_collision_exclusions": [l for l in shapes if l.startswith(FINGER_LINK_PREFIXES) and not l.endswith("hand_base_link")],
                "source_joint_counts": {"total": len(root.findall("joint")), "fixed": sum(j.get("type") == "fixed" for j in root.findall("joint")), "movable": len(joint_names)},
                "self_collision_ignored_pairs": sum(map(len, ignore.values())),
                "sphere_method": "one circumscribed sphere per source URDF collision geometry; radius covers all transformed mesh vertices plus 3 mm; conservative outer bound",
                "scene_default": "all non-planned joints zero; hand open masters/followers zero; planned left arm supplied by named IK configs"}
    (args.out / "model_report.json").write_text(json.dumps(metadata, indent=2) + "\n")
    print(json.dumps(metadata, indent=2))


if __name__ == "__main__":
    main()
