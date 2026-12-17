"""Build the floating FTP robot for Isaac Lab Newton from the original URDF."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import trimesh
from pxr import Gf, Usd, UsdGeom, UsdPhysics as P, Sdf
from scipy.spatial.transform import Rotation as R
from inspire_hands import hand_urdf

ROOT=Path(__file__).resolve().parents[1]
SOURCE=Path(hand_urdf('right').find('mujoco/compiler').get('meshdir'))
OUT=ROOT/'assets/generated/inspire/g1_ftp.usdc'


def vector(node,key):
    return np.fromstring(node.get(key,'0 0 0'),sep=' ') if node is not None else np.zeros(3)


def pose(element):
    o=element.find('origin')
    return vector(o,'xyz'),R.from_euler('xyz',vector(o,'rpy'))


def quat(r):
    x,y,z,w=r.as_quat()
    return Gf.Quatf(float(w),Gf.Vec3f(float(x),float(y),float(z)))


def transform(obj,p,r):
    obj.AddTranslateOp().Set(Gf.Vec3d(*p))
    obj.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(quat(r))


def build():
    src=ET.parse(SOURCE/'g1_29dof_rev_1_0_with_inspire_hand_FTP.urdf')
    OUT.parent.mkdir(parents=True,exist_ok=True)
    stage=Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage,1.)
    root=UsdGeom.Xform.Define(stage,'/G1').GetPrim()
    stage.SetDefaultPrim(root)
    P.ArticulationRootAPI.Apply(root)
    links={l.get('name'):l for l in src.findall('link')}
    parents={j.find('child').get('link'):j for j in src.findall('joint')}
    def world(name):
        if name not in parents:
            return np.zeros(3),R.identity()
        j=parents[name]
        p,r=world(j.find('parent').get('link'))
        x,q=pose(j)
        return p+r.apply(x),r*q
    for name,link in links.items():
        body=UsdGeom.Xform.Define(stage,'/G1/'+name)
        transform(body,*world(name))
        inertia=link.find('inertial')
        if inertia is None:
            continue
        P.RigidBodyAPI.Apply(body.GetPrim())
        api=P.MassAPI.Apply(body.GetPrim())
        api.CreateMassAttr(float(inertia.find('mass').get('value')))
        p,r=pose(inertia)
        api.CreateCenterOfMassAttr(Gf.Vec3f(*p))
        tensor=inertia.find('inertia')
        mat=np.array([[float(tensor.get('i'+min(i,j)+max(i,j))) for j in 'xyz'] for i in 'xyz'])
        eig,axes=np.linalg.eigh(mat)
        if np.linalg.det(axes)<0:
            axes[:,0]*=-1
        api.CreateDiagonalInertiaAttr(Gf.Vec3f(*eig))
        api.CreatePrincipalAxesAttr(quat(r*R.from_matrix(axes)))
        for tag in ('visual','collision'):
            for k,part in enumerate(link.findall(tag)):
                path=f'/G1/{name}/{tag}_{k}'
                if tag=='collision' and name=='pelvis_contour_link':
                    # The source G1 CAD mounts this shell on the pelvis.
                    # The URDF separates it with an identity fixed joint.
                    joint=parents[name]
                    pos,rot=pose(joint)
                    if (joint.get('type')!='fixed' or joint.find('parent').get('link')!='pelvis'
                        or np.linalg.norm(pos)>1e-10 or rot.magnitude()>1e-10):
                        raise ValueError('Pelvis shell frame changed')
                    path=f'/G1/pelvis/contour_collision_{k}'
                geom=part.find('geometry')[0]
                if geom.tag=='mesh':
                    obj=UsdGeom.Mesh.Define(stage,path)
                    mesh=trimesh.load(SOURCE/geom.get('filename'),process=False)
                    obj.CreatePointsAttr(mesh.vertices.astype('f'))
                    obj.CreateFaceVertexCountsAttr(np.full(len(mesh.faces),3,dtype='i'))
                    obj.CreateFaceVertexIndicesAttr(mesh.faces.flatten().astype('i'))
                    obj.CreateSubdivisionSchemeAttr('none')
                elif geom.tag=='sphere':
                    obj=UsdGeom.Sphere.Define(stage,path)
                    obj.CreateRadiusAttr(float(geom.get('radius')))
                elif geom.tag=='cylinder':
                    obj=UsdGeom.Cylinder.Define(stage,path)
                    obj.CreateRadiusAttr(float(geom.get('radius')))
                    obj.CreateHeightAttr(float(geom.get('length')))
                else:
                    raise ValueError(geom.tag)
                transform(obj,*pose(part))
                if tag=='collision':
                    obj.CreateVisibilityAttr('invisible')
                    P.CollisionAPI.Apply(obj.GetPrim())
                    if geom.tag=='mesh':
                        P.MeshCollisionAPI.Apply(obj.GetPrim()).CreateApproximationAttr('convexHull')
    UsdGeom.Scope.Define(stage,'/G1/joints')
    for child,j in parents.items():
        if links[child].find('inertial') is None:
            continue
        parent=j.find('parent').get('link')
        path='/G1/joints/'+j.get('name')
        p,r=pose(j)
        basis=R.identity()
        if j.get('type')=='fixed':
            joint=P.FixedJoint.Define(stage,path)
        else:
            joint=P.RevoluteJoint.Define(stage,path)
            axis=vector(j.find('axis'),'xyz')
            if axis[2]<0:
                basis=R.from_euler('x',np.pi)
            joint.CreateAxisAttr('XYZ'[np.argmax(abs(axis))])
            limit=j.find('limit')
            joint.CreateLowerLimitAttr(float(np.rad2deg(float(limit.get('lower')))))
            joint.CreateUpperLimitAttr(float(np.rad2deg(float(limit.get('upper')))))
            mimic=j.find('mimic')
            if mimic is not None:
                prim=joint.GetPrim()
                prim.AddAppliedSchema('NewtonMimicAPI')
                prim.CreateRelationship('newton:mimicJoint').SetTargets(['/G1/joints/'+mimic.get('joint')])
                prim.CreateAttribute('newton:mimicCoef0',Sdf.ValueTypeNames.Float).Set(float(np.rad2deg(float(mimic.get('offset','0')))))
                prim.CreateAttribute('newton:mimicCoef1',Sdf.ValueTypeNames.Float).Set(float(mimic.get('multiplier')))
        joint.CreateBody0Rel().SetTargets(['/G1/'+parent])
        joint.CreateBody1Rel().SetTargets(['/G1/'+child])
        joint.CreateLocalPos0Attr(Gf.Vec3f(*p))
        joint.CreateLocalRot0Attr(quat(r*basis))
        joint.CreateLocalRot1Attr(quat(basis))
    # Same internal thumb hinge overlap as the source hand bench.
    for side in ("left","right"):
        base=stage.GetPrimAtPath(f"/G1/{side}_base_link")
        P.FilteredPairsAPI.Apply(base).CreateFilteredPairsRel().SetTargets([f"/G1/{side}_thumb_2"])
    stage.GetRootLayer().Export(str(OUT))
    print(OUT)


if __name__=='__main__':
    build()
