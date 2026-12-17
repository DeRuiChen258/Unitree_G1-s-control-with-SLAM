"""Offline Inspire FTP grasp IK. A tall cylinder also excludes the cup opening."""
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares

DIGITS = ('thumb', 'index', 'middle', 'ring', 'little', 'base')


def solve(diameter):
    if not .06 <= diameter <= .10:
        raise ValueError('Expected cup diameter in metres, 60 to 100 mm')
    root = Path(os.environ['UNITREE_ACTION_ROOT']) / 'legged_rl_lab/source/legged_rl_lab/legged_rl_lab/data/robots/g1_description'
    xml = ET.parse(root/'inspire_hand/FTP_right_hand.urdf')
    xml.find('mujoco/compiler').attrib.update(meshdir=str(root), fusestatic='false', discardvisual='true')
    spec = mj.MjSpec.from_string(ET.tostring(xml.getroot(), encoding='unicode'))
    spec.worldbody.add_geom(name='cup', type=mj.mjtGeom.mjGEOM_CYLINDER, size=[diameter/2,.3,0])
    model = spec.compile()
    data = mj.MjData(model)
    cup = model.geom('cup').id
    groups = [[] for _ in DIGITS]
    for i in range(model.ngeom):
        if i == cup:
            continue
        name = model.body(model.geom_bodyid[i]).name
        groups[next((k for k,d in enumerate(DIGITS) if d in name),5)].append(i)
    active, coupled = [], []
    for j in xml.findall('joint'):
        if j.get('type') == 'fixed':
            continue
        idx = model.joint(j.get('name')).id
        mimic = j.find('mimic')
        if mimic is None:
            active.append(idx)
        else:
            coupled.append((idx,model.joint(mimic.get('joint')).id,float(mimic.get('multiplier')),float(mimic.get('offset','0'))))

    def gaps(x):
        data.qpos[active] = x[2:]
        for child,parent,scale,bias in coupled:
            data.qpos[child] = data.qpos[parent]*scale+bias
        mj.mj_fwdPosition(model,data)
        data.geom_xpos[cup,:2] = x[:2]
        return np.array([min(mj.mj_geomDistance(model,data,i,cup,.2,None) for i in group) for group in groups])

    def residual(x):
        error = gaps(x)*1000-.1
        return np.r_[np.where(error<0,10*error,error),2*(x[2:]-preferred)]

    preferred = np.array([1.14,.15,.8,.8,.8,.8])
    lo,hi = model.jnt_range[active].T
    lo[2:] = .15
    def candidate(start):
        return least_squares(residual,start,
                        bounds=(np.r_[.14,.04,lo],np.r_[.22,.125,hi]),max_nfev=100)
    starts = [np.r_[x,diameter/2+y,thumb,bend,[curl]*4]
              for x,y,thumb,bend,curl in ((.18,.042,1.14,.15,.8),(.20,.035,1.,.05,.5),
                                           (.19,.055,1.16,.01,.7),(.21,.06,.9,.2,.45))]
    fit = min(map(candidate,starts),key=lambda result: result.cost)
    clearance = gaps(fit.x)
    lines = np.zeros((5,6))
    for k,group in enumerate(groups[:5]):
        nearest = min(group,key=lambda i:mj.mj_geomDistance(model,data,i,cup,.2,None))
        mj.mj_geomDistance(model,data,nearest,cup,.2,lines[k])
    radial = (lines[:,3:5]-fit.x[:2])/(diameter/2)
    opposed = radial[1:] @ radial[0]
    return dict(thumb_dot=opposed.tolist(),center_xy_m=fit.x[:2].tolist(), angles_rad={model.joint(i).name:float(q) for i,q in enumerate(data.qpos)},
                gap_mm=dict(zip(DIGITS,(clearance*1000).tolist())),
                geometry_ok=bool(np.all(opposed<0) and np.all(clearance>=0) and np.all(clearance[:5]<.0005)))


if __name__ == '__main__':
    import json
    print(json.dumps(solve(.10),indent=2))
