#!/usr/bin/env python3
"""Read-only physics metadata inventory for G1_29 baseline and G1_23/DFX variants."""
import json
from pathlib import Path
import numpy as np
from pxr import Usd, UsdPhysics
root=Path(__file__).resolve().parents[1]
paths={
 'g1_29_inspire':root/'assets/robots/g1-29dof-inspire-base-fix-usd/g1_29dof_with_inspire_rev_1_0.usd',
 'g1_23_full':root/'assets/robots/g1-23-inspire-dfx/g1_23_with_inspire_dfx_merged.usd/g1_23_with_inspire_dfx/g1_23_with_inspire_dfx.usda',
 'hand_left':root/'assets/robots/g1-23-inspire-dfx/isolation/hand_left.usd/hand_left/hand_left.usda',
 'hand_left_mimic_fixed':root/'assets/robots/g1-23-inspire-dfx/isolation/hand_left_mimic_fixed.usd/hand_left_mimic_fixed/hand_left_mimic_fixed.usda',
}
out={}
for label,path in paths.items():
 stage=Usd.Stage.Open(str(path)); roots=[]; masses=[]; bad=[]; joints=[]; mimic=[]
 for p in stage.Traverse():
  if p.HasAPI(UsdPhysics.ArticulationRootAPI): roots.append(str(p.GetPath()))
  if p.HasAPI(UsdPhysics.MassAPI):
   api=UsdPhysics.MassAPI(p); mass=api.GetMassAttr().Get(); diag=api.GetDiagonalInertiaAttr().Get()
   if mass is not None:
    masses.append(float(mass))
    if float(mass)<=0 or (diag is not None and min(float(x) for x in diag)<=0): bad.append({'prim':str(p.GetPath()),'mass':float(mass),'diagonal_inertia':list(diag) if diag else None})
  if p.IsA(UsdPhysics.RevoluteJoint):
   drive=UsdPhysics.DriveAPI.Get(p,'angular')
   item={'name':str(p.GetName()),'lower_degrees':p.GetAttribute('physics:lowerLimit').Get(),'upper_degrees':p.GetAttribute('physics:upperLimit').Get()}
   if drive: item.update({'drive_stiffness_usd':drive.GetStiffnessAttr().Get(),'drive_damping_usd':drive.GetDampingAttr().Get(),'drive_max_force':drive.GetMaxForceAttr().Get()})
   joints.append(item)
  for a in p.GetAttributes():
   if 'mimic' in a.GetName().lower(): mimic.append({'prim':str(p.GetPath()),'attribute':a.GetName(),'value':str(a.Get())})
 out[label]={'path':str(path),'articulation_roots':roots,'root_count':len(roots),'revolute_count':len(joints),'mass_count':len(masses),'mass_min_kg':min(masses) if masses else None,'nonpositive_mass_or_inertia':bad,'joint_samples':joints[:8],'mimic_attribute_count':len(mimic),'mimic_samples':mimic[:12]}
report=root/'results/g1_23_integration/usd_physics_inspection.json'; report.write_text(json.dumps(out,indent=2)+'\n'); print('USD_PHYSICS_INSPECTION_PASS',report)
