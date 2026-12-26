"""Compare reference left hand and current left hand in their palm frames."""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pinocchio as pin

project = Path(__file__).resolve().parents[4]
out = Path(__file__).resolve().parent
reference = project / 'runtime/references/h1_mujoco/inspire/inspire_left.xml'
current = project / 'assets/robots/g1-23-inspire-dfx/independent-drives/hand_left.urdf'
model = mujoco.MjModel.from_xml_path(str(reference))
data = mujoco.MjData(model)
pm = pin.buildModelFromUrdf(str(current))
pd = pm.createData()
digits = ('index', 'middle', 'ring', 'pinky', 'thumb')

def mj_joint(name):
    return model.joint(name).id

def set_poses(q, pitch, yaw, coupled):
    data.qpos[:] = 0
    pq = pin.neutral(pm)
    for name in digits[:-1]:
        data.joint(name + '_proximal_joint').qpos = q
        follower = np.clip(1.1169*q - (.05 if name == 'index' else .15), -.04545, 1.56) if coupled else q
        data.joint(name + '_intermediate_joint').qpos = follower
        for suffix,value in (('proximal',q),('intermediate',q)):
            j=pm.getJointId('L_'+name+'_'+suffix+'_joint')
            pq[pm.joints[j].idx_q]=value
    for name, value in (('thumb_proximal_yaw',yaw),('thumb_proximal_pitch',pitch),
                         ('thumb_intermediate',.15+1.33*pitch if coupled else 1.6*pitch),
                         ('thumb_distal',.15+.66*pitch if coupled else 2.4*pitch)):
        data.joint(name+'_joint').qpos=value
    for name,value in (('thumb_proximal_yaw',yaw),('thumb_proximal_pitch',pitch),
                        ('thumb_intermediate',1.6*pitch),('thumb_distal',2.4*pitch)):
        j=pm.getJointId('L_'+name+'_joint');pq[pm.joints[j].idx_q]=value
    mujoco.mj_kinematics(model,data)
    pin.framesForwardKinematics(pm,pd,pq)
    return pq

def aligned():
    source=[];target=[]
    for d in digits:
        n=d+'_proximal_joint' if d!='thumb' else 'thumb_proximal_yaw_joint'
        mid=mj_joint(n);jid=pm.getJointId('L_'+n)
        source.append(data.xanchor[mid].copy());target.append(pd.oMi[jid].translation.copy())
    x=np.array(source);y=np.array(target)
    xc=x.mean(0);yc=y.mean(0)
    u,_,vt=np.linalg.svd((x-xc).T@(y-yc));fix=np.eye(3);fix[-1,-1]=np.linalg.det(vt.T@u.T)
    rot=vt.T@fix@u.T; trans=yc-rot@xc
    return rot,trans,np.linalg.norm(x@rot.T+trans-y,axis=1)

set_poses(0,0,0,False)
rot,trans,anchor_error=aligned()
frames=[]
for d in digits:
    for suffix in (('proximal','intermediate') if d!='thumb' else ('proximal_yaw','proximal_pitch','intermediate','distal')):
        n=d+'_'+suffix+'_joint'; j=mj_joint(n);p=pm.getJointId('L_'+n)
        mj_axis=rot@data.xaxis[j]; pin_axis=pd.oMi[p].rotation@np.array([0,0,1. if n == 'thumb_proximal_yaw_joint' else -1.])
        frames.append({'joint':n,'anchor_error_mm':float(np.linalg.norm(rot@data.xanchor[j]+trans-pd.oMi[p].translation)*1000),'axis_dot':float(mj_axis@pin_axis)})
# Transfer each current fingertip frame into the reference distal body at
# the shared zero pose. This compares the same material point, while the
# author's fingertip sites remain separately recorded in the result.
set_poses(0,0,0,False)
tip_local = {}
for d in digits:
    body = data.body(d + ('_distal' if d == 'thumb' else '_intermediate'))
    current_tip = pd.oMf[pm.getFrameId('L_'+d+'_tip')].translation
    tip_local[d] = body.xmat.reshape(3,3).T @ (rot.T @ (current_tip-trans) - body.xpos)
trajectories={}
for coupled in (False,True):
    rows=[]
    for q in np.linspace(.15,1.2,8):
        set_poses(float(q),.3,.6,coupled)
        points={}
        for d in digits:
            body = data.body(d + ('_distal' if d == 'thumb' else '_intermediate'))
            ref=rot@(body.xpos + body.xmat.reshape(3,3)@tip_local[d])+trans
            ref_site=rot@data.site('left_'+d+'_tip').xpos+trans
            actual=pd.oMf[pm.getFrameId('L_'+d+'_tip')].translation
            points[d]={'reference_m':ref.tolist(),'reference_named_site_m':ref_site.tolist(),'current_m':actual.tolist(),'difference_mm':float(np.linalg.norm(ref-actual)*1000)}
        rows.append({'finger_proximal_rad':float(q),'thumb_pitch_rad':.3,'thumb_yaw_rad':.6,'points':points})
    trajectories['reference_equal_joint_positions' if not coupled else 'reference_equality_coupling']=rows
result={'reference_sha256':hashlib.sha256(reference.read_bytes()).hexdigest(),'current_sha256':hashlib.sha256(current.read_bytes()).hexdigest(),'alignment':{'method':'proper rigid fit of five palm joint anchors at zero','rotation':rot.tolist(),'translation_m':trans.tolist(),'anchor_residual_mm':(anchor_error*1000).tolist()},'joint_frames':frames,'reference_tip_local_from_current_neutral':{k:v.tolist() for k,v in tip_local.items()},'trajectories':trajectories,
'reference_dynamic':{'body_mass_kg':{model.body(i).name:float(model.body_mass[i]) for i in range(model.nbody)},'body_inertia_kg_m2':{model.body(i).name:model.body_inertia[i].tolist() for i in range(model.nbody)},'body_ipos_m':{model.body(i).name:model.body_ipos[i].tolist() for i in range(model.nbody)},'geom_count':model.ngeom,'actuator_count':model.nu,'equality_count':model.neq},
'current_inertials':{l.attrib['name']:{'mass_kg':float(l.find('inertial/mass').attrib['value']),'origin':l.find('inertial/origin').attrib,'inertia':l.find('inertial/inertia').attrib} for l in ET.parse(current).getroot().findall('link') if l.find('inertial/mass') is not None}}
inertias = {}
for link, value in result['current_inertials'].items():
    name = link.removeprefix('L_')
    if name == 'hand_base_link':
        name = 'base'
    if name not in result['reference_dynamic']['body_mass_kg']:
        continue
    entries = value['inertia']
    xx, yy, zz, xy, xz, yz = [float(entries[key]) for key in ('ixx','iyy','izz','ixy','ixz','iyz')]
    principal = np.linalg.eigvalsh([[xx,xy,xz],[xy,yy,yz],[xz,yz,zz]])
    ref = np.sort(result['reference_dynamic']['body_inertia_kg_m2'][name])
    inertias[name] = {'current_mass_kg':value['mass_kg'],
        'reference_mass_kg':result['reference_dynamic']['body_mass_kg'][name],
        'current_principal_kg_m2':principal.tolist(), 'reference_principal_kg_m2':ref.tolist(),
        'principal_relative_error':(abs(ref-principal)/principal).tolist()}
result['inertia_comparison'] = inertias
(out/'comparison.json').write_text(json.dumps(result,indent=2)+'\n')
print('anchor mm', result['alignment']['anchor_residual_mm']);print('frames',frames)
for k,rows in trajectories.items():print(k,{d:[round(r['points'][d]['difference_mm'],2) for r in rows] for d in digits})
print('reference masses',sum(model.body_mass),{model.body(i).name:round(float(model.body_mass[i]),6) for i in range(model.nbody)})
