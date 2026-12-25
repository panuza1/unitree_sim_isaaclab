"""Inspect and probe the six URDF follower relationships in the live USD stage."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

SOURCE = (Path(__file__).resolve().parents[2] /
          "xr_teleoperate/assets/inspire_hand/inspire_hand_left.urdf")


def configure(stage, mode, record):
    from pxr import PhysxSchema, Usd, UsdPhysics

    urdf = ET.parse(SOURCE)
    joints = {
        prim.GetName(): prim
        for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/Robot"), Usd.TraverseInstanceProxies())
        if prim.IsA(UsdPhysics.RevoluteJoint) and prim.GetName().startswith("L_")
    }
    followers = {}
    for joint in urdf.findall("joint"):
        mimic = joint.find("mimic")
        if mimic is None:
            continue
        name, leader = joint.attrib["name"], mimic.attrib["joint"]
        ratio = float(mimic.get("multiplier", "1"))
        offset = float(mimic.get("offset", "0"))
        target, reference = joints[name], joints[leader]
        axis = target.GetAttribute("physics:axis").Get()
        reference_axis = reference.GetAttribute("physics:axis").Get()
        assert target.GetAttribute("physics:jointEnabled").Get() is not False
        assert reference.GetAttribute("physics:jointEnabled").Get() is not False
        limits = {
            prim.GetName(): [prim.GetAttribute(f"physics:{bound}Limit").Get()
                             for bound in ("lower", "upper")]
            for prim in (target, reference)
        }
        declared = {
            "apis": target.GetAppliedSchemas(),
            "raw_apis": str(target.GetMetadata("apiSchemas")),
            "newton_reference": list(map(str, target.GetRelationship("newton:mimicJoint").GetTargets())),
            "newton_coefficients": [target.GetAttribute(f"newton:mimicCoef{i}").Get() for i in (0, 1)],
            "target_axis": axis, "reference_axis": reference_axis, "limits_deg": limits,
            "target_local_rot": [str(target.GetAttribute(f"physics:localRot{i}").Get()) for i in (0, 1)],
            "reference_local_rot": [str(reference.GetAttribute(f"physics:localRot{i}").Get()) for i in (0, 1)],
            "urdf_axis": joint.find("axis").attrib["xyz"],
            "urdf_joint_limits": joint.find("limit").attrib,
        }
        if mode in ("physx", "uncoupled", "mapped"):
            target.RemoveAppliedSchema("NewtonMimicAPI")
            if target.HasAPI("NewtonMimicAPI"):
                raise RuntimeError(f"Newton mimic still composed on {name}")
        if mode == "physx":
            api = PhysxSchema.PhysxMimicJointAPI.Apply(target, "rot" + axis)
            if not api:
                raise RuntimeError(f"Could not apply PhysX mimic for {name}")
            api.CreateReferenceJointRel().SetTargets([reference.GetPath()])
            api.CreateReferenceJointAxisAttr().Set("rot" + reference_axis)
            api.CreateGearingAttr().Set(-ratio)
            api.CreateOffsetAttr().Set(-math.degrees(offset))
        followers[name] = (leader, ratio, offset)
        record(type="coupling_schema", mode=mode, follower=name, leader=leader,
               ratio=ratio, offset_rad=offset, before=declared, after=target.GetAppliedSchemas())
    return followers


def targets(default, names, followers, step, settle, mode):
    """A low-amplitude simultaneous ramp with six named leader commands."""
    target = default.clone()
    if mode == "mapped":
        elapsed = step - settle + 1
        progress = min(max(elapsed / 100, 0), 1, max((300 - elapsed) / 100, 0))
    else:
        progress = min(max((step - settle + 1) / 40, 0), 1)
    if progress:
        for name in sorted({link[0] for link in followers.values()} | {"L_thumb_proximal_yaw_joint"}):
            target[0, names.index(name)] = 0.08 * progress
    if mode == "mapped":
        for name, (leader, ratio, offset) in followers.items():
            target[0, names.index(name)] = ratio * target[0, names.index(leader)] + offset
    return target
