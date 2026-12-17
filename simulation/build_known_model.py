"""Derive the controller's own robot model from the actual G1 USD CAD inertias."""
import hashlib
import json
from pathlib import Path
import mujoco as mj
import numpy as np
from pxr import Usd,UsdGeom,UsdPhysics
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[1]
SOURCE=ROOT.parent/"Action/G1_Walk/deploy/g1_deploy/assets/scene_29dof.xml"
USD=ROOT.parent/"Action/Unitree_rl/assets/unitree_model/G1/29dof/usd/g1_29dof_rev_1_0/g1_29dof_rev_1_0.usd"


def rest_body_frames(spec):
    model=spec.compile();data=mj.MjData(model)
    data.qpos[:7]=[0.,0.,0.,1.,0.,0.,0.];data.qpos[7:]=0.
    mj.mj_kinematics(model,data)
    return {mj.mj_id2name(model,mj.mjtObj.mjOBJ_BODY,i):(data.xpos[i].copy(),data.xmat[i].reshape(3,3).copy())
        for i in range(1,model.nbody)}


def derive_cad_joint_frames(spec,stage):
    before=rest_body_frames(spec);patches=[]
    def rotation(q):return Rotation.from_quat(np.r_[np.array(q.GetImaginary()),float(q.GetReal())]).as_matrix()
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdPhysics.RevoluteJoint):continue
        source=UsdPhysics.RevoluteJoint(prim);joint=spec.joint(prim.GetName())
        if joint is None:raise ValueError("Unknown own-CAD joint: "+prim.GetName())
        parents=source.GetBody0Rel().GetTargets();children=source.GetBody1Rel().GetTargets()
        if len(parents)!=1 or len(children)!=1:raise ValueError("Own CAD joint body relationship")
        body=spec.body(children[0].name)
        if body is None or body.parent.name!=parents[0].name:raise ValueError("Own CAD/MJCF topology differs: "+prim.GetName())
        R0=rotation(source.GetLocalRot0Attr().Get());R1=rotation(source.GetLocalRot1Attr().Get())
        R=R0@R1.T;pos1=np.array(source.GetLocalPos1Attr().Get());pos0=np.array(source.GetLocalPos0Attr().Get())
        old={"position":body.pos.tolist(),"quaternion_wxyz":body.quat.tolist(),"joint_position":joint.pos.tolist(),"axis":joint.axis.tolist()}
        body.pos=pos0-R@pos1;quat=Rotation.from_matrix(R).as_quat();body.quat=quat[[3,0,1,2]]
        joint.pos=pos1;joint.axis=R1@np.eye(3)["XYZ".index(source.GetAxisAttr().Get())]
        patches.append({"source":str(prim.GetPath()),"body":body.name,"old":old,
            "position":body.pos.tolist(),"quaternion_wxyz":body.quat.tolist(),"joint_position":joint.pos.tolist(),"axis":joint.axis.tolist()})
    after=rest_body_frames(spec);rebased=[]
    # Legacy mesh coordinates use the old link frames. Preserve their neutral
    # physical placement while expressing them in the corrected CAD frames.
    for name,(old_p,old_R) in before.items():
        new_p,new_R=after[name];R=new_R.T@old_R;t=new_R.T@(old_p-new_p);body=spec.body(name)
        for element in [*body.geoms,*body.sites]:
            element.pos=R@element.pos+t
            q=Rotation.from_matrix(R@Rotation.from_quat(np.array(element.quat)[[1,2,3,0]]).as_matrix()).as_quat()
            element.quat=q[[3,0,1,2]]
        if np.linalg.norm(t)>1e-6 or np.linalg.norm(R-np.eye(3))>1e-6:
            rebased.append({"body":name,"old_to_cad_translation":t.tolist(),"old_to_cad_rotation":R.tolist()})
    return patches,rebased


def main():
    out=ROOT/"assets/generated";out.mkdir(parents=True,exist_ok=True)
    spec=mj.MjSpec.from_file(str(SOURCE))
    spec.compiler.meshdir=str(SOURCE.parent/"meshes")
    # This is a robot model, not a control-time terrain model.
    for geom in list(spec.worldbody.geoms):
        spec.delete(geom)
    stage=Usd.Stage.Open(str(USD));patches=[]
    kinematic_patches,geometry_frame_rebases=derive_cad_joint_frames(spec,stage)
    # Explicit-torque plant: native drive gains are cleared at launch. The
    # inherited MuJoCo demo's passive damping/friction are not in that plant.
    passive=[]
    for joint in spec.joints:
        if joint.name:
            passive.append({"joint":joint.name,"old_damping":joint.damping.tolist(),"old_frictionloss":joint.frictionloss})
            joint.damping=np.zeros_like(joint.damping);joint.frictionloss=0.
    if UsdGeom.GetStageMetersPerUnit(stage)!=1.:raise ValueError("USD unit mismatch")
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if not prim.HasAPI(UsdPhysics.MassAPI):continue
        api=UsdPhysics.MassAPI(prim);name=prim.GetName()
        body=spec.body(name)
        if body is None:raise ValueError(f"Unknown CAD body {name}")
        old=float(body.mass)
        mass=float(api.GetMassAttr().Get())
        com=api.GetCenterOfMassAttr().Get();inertia=api.GetDiagonalInertiaAttr().Get();axes=api.GetPrincipalAxesAttr().Get()
        if not mass>0 or not all(float(v)>0 for v in inertia):raise ValueError(f"Invalid CAD inertia {name}")
        body.mass=mass;body.ipos=np.array(com)
        body.inertia=np.array(inertia)
        body.iquat=np.r_[axes.GetReal(),np.array(axes.GetImaginary())]
        patches.append({"body":name,"old_mass":old,"mass":mass,"center_of_mass":list(com),"inertia":list(inertia),
                        "inertia_wxyz":body.iquat.tolist()})
    # The legacy MJCF has four pad spheres; the actual USD also has a midfoot
    # box and a fifth toe sphere. Derive these own-robot colliders exactly.
    cache=UsdGeom.XformCache();foot_colliders=[]
    for side in ["left","right"]:
        name=f"{side}_ankle_roll_link";body=spec.body(name)
        for geom in list(body.geoms):
            if geom.contype or geom.conaffinity:spec.delete(geom)
        prim=stage.GetPrimAtPath(f"/g1_29dof_rev_1_0/{name}")
        inverse=np.linalg.inv(np.array(cache.GetLocalToWorldTransform(prim)).T)
        for collider in Usd.PrimRange(prim,Usd.TraverseInstanceProxies()):
            if not collider.HasAPI(UsdPhysics.CollisionAPI):continue
            if UsdPhysics.CollisionAPI(collider).GetCollisionEnabledAttr().Get() is False:continue
            transform=inverse@np.array(cache.GetLocalToWorldTransform(collider)).T
            scale=np.linalg.norm(transform[:3,:3],axis=0);rotation=transform[:3,:3]/scale
            quat=np.empty(4);mj.mju_mat2Quat(quat,rotation.reshape(-1))
            if collider.IsA(UsdGeom.Sphere):
                if np.ptp(scale)>1e-7:raise ValueError("Nonuniform foot sphere")
                kind=mj.mjtGeom.mjGEOM_SPHERE;size=[float(UsdGeom.Sphere(collider).GetRadiusAttr().Get())*scale[0],0,0]
            elif collider.IsA(UsdGeom.Cube):
                kind=mj.mjtGeom.mjGEOM_BOX;size=scale*float(UsdGeom.Cube(collider).GetSizeAttr().Get())/2
            else:raise ValueError(f"Unreviewed foot collider {collider.GetTypeName()}")
            body.add_geom(name=f"{side}_cad_sole_{len(foot_colliders)}",type=kind,size=size,pos=transform[:3,3],quat=quat,
                          group=0,contype=1,conaffinity=1,density=0)
            foot_colliders.append({"source":str(collider.GetPath()),"type":str(kind),"position":transform[:3,3].tolist(),
                                  "size":list(map(float,size)),"quaternion_wxyz":quat.tolist()})
    model=spec.compile()
    target=out/"g1_cad_dynamics.xml";target.write_text(spec.to_xml())
    loaded=mj.MjModel.from_xml_path(str(target))
    # MjSpec.to_xml rounds decimal text; check against that serialization precision.
    if abs(model.body_mass.sum()-loaded.body_mass.sum())>1e-5:raise ValueError("Saved model round-trip")
    provenance={"source_mjcf":str(SOURCE),"source_mjcf_sha256":hashlib.sha256(SOURCE.read_bytes()).hexdigest(),
                "source_usd":str(USD),"source_usd_sha256":hashlib.sha256(USD.read_bytes()).hexdigest(),
                "derived_model":str(target),"sha256":hashlib.sha256(target.read_bytes()).hexdigest(),
                "mass":float(model.body_mass.sum()),"patches":patches,"foot_colliders":foot_colliders,
                "kinematic_patches":kinematic_patches,"geometry_frame_rebases":geometry_frame_rebases,"explicit_torque_passive_parameters":passive,
                "scope":"Own robot CAD only; no simulation episode/world/terrain state"}
    (out/"g1_dynamics_provenance.json").write_text(json.dumps(provenance,indent=2))
    print("G1 derived CAD mass",provenance["mass"],target)


if __name__=="__main__":main()
