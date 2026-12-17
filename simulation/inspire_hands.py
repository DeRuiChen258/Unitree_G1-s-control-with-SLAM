"""Inspire FTP articulated hands for contact development, from the G1 source URDF."""
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np


def hand_urdf(side):
    root = Path(os.environ['UNITREE_ACTION_ROOT']) / 'legged_rl_lab/source/legged_rl_lab/legged_rl_lab/data/robots/g1_description'
    xml = ET.parse(root/f'inspire_hand/FTP_{side}_hand.urdf')
    xml.find('mujoco/compiler').attrib.update(meshdir=str(root), fusestatic='false', discardvisual='true')
    return xml


def add_hand(scene, parent, side):
    xml = hand_urdf(side)
    spec = mj.MjSpec.from_string(ET.tostring(xml.getroot(), encoding='unicode'))
    spec.compile()
    hand = ET.fromstring(spec.to_xml())
    scene.find('compiler').set('meshdir', hand.find('compiler').get('meshdir'))
    scene.find('asset').extend(hand.find('asset'))
    wrist = hand.find('worldbody/body')
    parent.append(wrist)
    for geom in wrist.iter('geom'):
        geom.set('rgba', '.22 .31 .39 1' if 'sensor' in geom.get('mesh') else '.84 .86 .89 1')
    if side=='left':
        # A single convex hull bridges the recessed palm and makes the cup
        # hover over the tactile pad. Partition the complete original mesh.
        import trimesh
        from scipy.spatial import ConvexHull
        mesh = trimesh.load(Path(hand.find('compiler').get('meshdir'))/'meshes/left_base_link.STL')
        base = wrist.find(".//body[@name='left_base_link']")
        base.find('geom').attrib.update(contype='0',conaffinity='0')
        for k,(lo,hi) in enumerate(zip([-.001,.08,.095,.104,.138],[.08,.095,.104,.138,.162])):
            patch = mesh.slice_plane([0,0,lo],[0,0,1]).slice_plane([0,0,hi],[0,0,-1])
            pts = patch.vertices[ConvexHull(patch.vertices).vertices]
            name = f'left_palm_segment_{k}'
            ET.SubElement(scene.find('asset'),'mesh',name=name,vertex=numbers(pts.ravel()))
            ET.SubElement(base,'geom',name=name,type='mesh',mesh=name,rgba='0 0 0 0')
    if side=='right':
        for body in wrist.iter('body'):
            name = body.get('name')
            if body.find('joint') is not None:
                ET.SubElement(body,'site',name=name,type='sphere',size='.10',rgba='0 0 0 0')
                ET.SubElement(scene.find('sensor'),'touch',name=name,site=name)
    for joint in wrist.iter('joint'):
        joint.attrib.update(damping='.012', armature='.00035',solreflimit='.002 1')
    for j in xml.findall('joint'):
        if j.get('type') == 'fixed':
            continue
        name = j.get('name')
        mimic = j.find('mimic')
        if mimic is not None:
            coeff = f"{mimic.get('offset','0')} {mimic.get('multiplier')} 0 0 0"
            ET.SubElement(scene.find('equality'), 'joint', joint1=name, joint2=mimic.get('joint'),
                          polycoef=coeff, solref='.002 1')
        else:
            limit = j.find('limit')
            ET.SubElement(scene.find('actuator'), 'position', name=name, joint=name,
                          kp='6', kv='.12', ctrlrange=f"{limit.get('lower')} {limit.get('upper')}",
                          forcerange=f"-{limit.get('effort')} {limit.get('effort')}")
    # The base and proximal thumb share the hinge volume in the source CAD.
    ET.SubElement(scene.find('contact'), 'exclude', body1=side+'_base_link', body2=side+'_thumb_2')
    return wrist


def numbers(x):
    return ' '.join(str(float(v)) for v in x)


def contact_scene(diameter, mu, *, audit=False):
    scene = ET.fromstring('''<mujoco>
      <compiler angle="radian"/>
      <option timestep=".001" integrator="implicitfast" cone="elliptic" impratio="10" iterations="80"/>
      <default><geom solref=".004 1" solimp=".95 .99 .001"/></default>
      <asset/><sensor/><contact/><worldbody>
        <light pos=".2 -.4 1" dir="0 0 -1"/>
        <geom name="table" type="box" pos="0 0 -.025" size=".45 .45 .025" rgba=".5 .43 .33 1"/>
      </worldbody><equality/><actuator/></mujoco>''')
    world = scene.find('worldbody')
    for side in ('right','left'):
        mount = ET.SubElement(world,'body',name=side+'_stage')
        ET.SubElement(mount,'inertial',pos='0 0 0',mass='.1',diaginertia='.001 .001 .001')
        for axis, direction in zip('xyz',np.eye(3)):
            name = side+'_'+axis
            ET.SubElement(mount,'joint',name=name,type='slide',axis=numbers(direction))
            ET.SubElement(scene.find('actuator'),'position',name=name,joint=name,kp='5000',kv='140',
                          forcerange='-60 60')
        wrist = add_hand(scene,mount,side)
        if side == 'left':
            # Tip the fingers down 3.7 degrees to seat the palm before the knuckles.
            c,s = np.cos(.065/2),np.sin(.065/2)
            wrist.set('quat',numbers(.5*np.array([c+s,s-c,c+s,s-c])))
    add_cup(scene,diameter,mu,[0,0,.07],audit)
    return mj.MjModel.from_xml_string(ET.tostring(scene,encoding='unicode'))


def add_cup(scene, diameter, mu, center, audit=False):
    cup = ET.SubElement(scene.find('worldbody'),'body',name='cup',pos=numbers(center))
    ET.SubElement(cup,'freejoint')
    theta = np.arange(24)*np.pi/12
    ring = np.stack([np.cos(theta),np.sin(theta)],axis=1)
    outer = diameter/2*ring
    inner = (diameter/2-.005)*ring

    def prism(name,points,z1,z2,mass,friction):
        verts = [[x,y,z] for z in (z1,z2) for x,y in points]
        ET.SubElement(scene.find('asset'),'mesh',name=name,vertex=numbers(np.ravel(verts)))
        ET.SubElement(cup,'geom',name=name,type='mesh',mesh=name,mass=str(mass),
                      friction=f'{friction} .005 .0001',rgba='.86 .055 .035 1')

    prism('Base',outer,-.07,-.065,.03,1.)
    for i in range(24):
        j = (i+1)%24
        prism(f'Wall{i:02}',[outer[i],outer[j],inner[j],inner[i]],-.065,.07,.17/24,mu)
    if audit:
        # Only present during read-only replay. Cover the bore and space above the rim.
        verts = [[x,y,z] for z in (-.065,.235) for x,y in inner]
        ET.SubElement(scene.find('asset'),'mesh',name='bore',vertex=numbers(np.ravel(verts)))
        ET.SubElement(cup,'geom',name='bore',type='mesh',mesh='bore',
                      mass='0',contype='0',conaffinity='0',rgba='0 0 0 0')



def articulated_g1(*, table_xy=None, diameter=.1, mu=1000., audit=False):
    """Build a separate full-body model; retain the 29 original motor names."""
    root = Path(__file__).resolve().parents[1]
    scene = ET.parse(root/'assets/generated/g1_cad_dynamics.xml').getroot()
    original = Path(scene.find('compiler').get('meshdir'))
    assets = scene.find('asset')
    for mesh in assets.findall('mesh'):
        if mesh.get('name').endswith('_rubber_hand'):
            assets.remove(mesh)
        else:
            mesh.set('file',str(original/mesh.get('file')))
    for section in ('equality','contact'):
        if scene.find(section) is None:
            ET.SubElement(scene,section)
    source = Path(hand_urdf('right').find('mujoco/compiler').get('meshdir'))
    robot = ET.parse(source/'g1_29dof_rev_1_0_with_inspire_hand_FTP.urdf')
    for side in ('left','right'):
        name = side+'_wrist_yaw_link'
        wrist = scene.find(f".//body[@name='{name}']")
        wrist.remove(wrist.find(f"geom[@mesh='{side}_rubber_hand']"))
        inertia = robot.find(f"link[@name='{name}']/inertial")
        if inertia.find('origin').get('rpy') != '0 0 0':
            raise ValueError('Unexpected wrist inertia orientation')
        matrix = inertia.find('inertia')
        wrist.find('inertial').attrib = dict(
            mass=inertia.find('mass').get('value'),pos=inertia.find('origin').get('xyz'),
            fullinertia=' '.join(matrix.get(k) for k in ('ixx','iyy','izz','ixy','ixz','iyz')))
        attachment = add_hand(scene,wrist,side)
        wrist.remove(attachment)
        wrist.extend(attachment.findall('body'))
    if table_xy is not None:
        world=scene.find('worldbody')
        ET.SubElement(scene.find(".//body[@name='torso_link']"),'camera',name='ego',
                      pos='.12 0 .30',xyaxes=numbers([0,-1,0,np.sin(.35),0,np.cos(.35)]),
                      fovy=str(np.degrees(2*np.arctan(.75*20.955/28))))
        ET.SubElement(scene,'option',timestep='.001',integrator='implicitfast',cone='elliptic',impratio='10')
        ET.SubElement(world,'geom',name='floor',type='plane',size='3 3 .01',solref='.004 1')
        ET.SubElement(world,'geom',name='table',type='box',size='.175 .225 .25',
                      pos=numbers([*table_xy,.25]),rgba='.5 .43 .33 1')
        add_cup(scene,diameter,mu,[*table_xy,.58],audit)
    base=scene.find(".//body[@name='left_base_link']")
    pad=base.find("body[@name='left_palm_force_sensor']")
    ET.SubElement(base,'site',name='support_pad',pos=pad.get('pos'),type='sphere',size='.03',rgba='0 0 0 0')
    ET.SubElement(scene.find('sensor'),'touch',name='support_pad',site='support_pad')
    model = mj.MjModel.from_xml_string(ET.tostring(scene,encoding='unicode'))
    if (model.nq,model.nu,model.neq)!=(60 if table_xy is None else 67,41,12):
        raise ValueError('Unexpected articulated joint or actuator mapping')
    return model
