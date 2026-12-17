"""Massless wrist reference frames for the original point-task interface."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np

OFFSETS=np.vstack([np.eye(3),-np.eye(3)])*.16
DIRECTORY=Path(__file__).resolve().parents[1]/'assets/generated'
OUTPUT=DIRECTORY/'g1_ftp_frames.xml'


def hand_inertias():
    """Reduce the source FTP subtree at the open-hand pose for 29-DOF WBC."""
    import mujoco as mj
    from inspire_hands import hand_urdf
    source=Path(hand_urdf('right').find('mujoco/compiler').get('meshdir'))
    xml=ET.parse(source/'g1_29dof_rev_1_0_with_inspire_hand_FTP.urdf')
    for link in xml.findall('link'):
        for geom in link.findall('collision')+link.findall('visual'):
            link.remove(geom)
    m=mj.MjModel.from_xml_string(ET.tostring(xml.getroot(),encoding='unicode'))
    d=mj.MjData(m)
    mj.mj_forward(m,d)
    result={}
    for side in ('left','right'):
        root=m.body(side+'_wrist_yaw_link').id
        indices=[root]
        for i in range(root+1,m.nbody):
            if m.body_parentid[i] in indices:
                indices.append(i)
        mass=m.body_subtreemass[root]
        center=d.subtree_com[root]
        rot=d.xmat[root].reshape(3,3)
        pos=rot.T@(center-d.xpos[root])
        inertia=np.zeros((3,3))
        for i in indices:
            offset=d.xipos[i]-center
            axes=d.ximat[i].reshape(3,3)
            inertia+=axes@np.diag(m.body_inertia[i])@axes.T
            inertia+=m.body_mass[i]*(np.eye(3)*(offset@offset)-np.outer(offset,offset))
        I=rot.T@inertia@rot
        result[side]=dict(mass=str(float(mass)),pos=' '.join(map(str,pos)),
                          fullinertia=' '.join(map(str,I[[0,1,2,0,0,1],[0,1,2,1,2,2]])))
    return result


def build():
    tree=ET.parse(DIRECTORY/'g1_cad_dynamics.xml')
    inertias=hand_inertias()
    for side in ('left','right'):
        wrist=tree.find(f".//body[@name='{side}_wrist_yaw_link']")
        inertial=wrist.find('inertial')
        inertial.attrib.clear()
        inertial.attrib.update(inertias[side])
        print(side,inertial.attrib)
        for k,offset in enumerate(OFFSETS):
            ET.SubElement(wrist,'body',name=f'{side}_ftp_frame_{k}',pos=' '.join(map(str,offset)))
    tree.write(OUTPUT,encoding='unicode')


if __name__=='__main__':
    build()
