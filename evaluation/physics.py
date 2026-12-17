"""Independent per-physics-step MJWarp contact/penetration evaluator."""
import json
from pathlib import Path
import numpy as np


class PhysicsAudit:
    def __init__(self, output, swept=False, compact=False):
        self.compact=compact
        import warp as wp
        import mujoco_warp as mjw
        import mujoco as mj
        from isaaclab_newton.physics.newton_manager import NewtonManager
        self.wp=wp;self.mjw=mjw;self.manager=NewtonManager;self.solver=NewtonManager._solver
        self.data=self.solver.mjw_data;self.model=self.solver.mjw_model
        source=self.solver.mj_model
        mapping=self.solver.mjc_geom_to_newton_shape.numpy()[0]
        labels=NewtonManager.get_model().shape_label
        self.labels=[]
        for i in range(source.ngeom):
            shape=int(mapping[i])
            self.labels.append(labels[shape] if 0<=shape<len(labels) else (mj.mj_id2name(source,mj.mjtObj.mjOBJ_GEOM,i) or f"geom_{i}"))
        self.capacity=int(self.data.naconmax)
        self.ids=wp.array(np.arange(self.capacity,dtype=np.int32),dtype=wp.int32,device=self.data.nacon.device)
        self.forces=wp.zeros(self.capacity,dtype=wp.spatial_vector,device=self.data.nacon.device)
        self.output=Path(output);self.output.mkdir(parents=True,exist_ok=True)
        self.file=(self.output/"contacts.jsonl").open("w")
        self.steps=0;self.maximum=0.;self.maximum_unallowed=0.;self.forbidden_steps=0;self.capacity_hit=False
        self.max_contacts=0;self.pairs={}
        self.sweep=None;self.support_classifier=None
        if swept:
            import copy
            from .sweep import SweptCollisionAudit,install_box_geometry
            # SolverMuJoCo keeps a CPU template but updates sizes/transforms in
            # the runtime MJWarp model. Audit an independent runtime snapshot,
            # rather than mistaking template contact shells for true geometry.
            geometry_model=copy.copy(source);snapshot={}
            for name in ["geom_size","geom_pos","geom_quat","geom_margin","geom_gap","body_pos","body_quat","jnt_pos","jnt_axis",
                         "jnt_solref","jnt_solimp","jnt_range","dof_damping","dof_armature","dof_frictionloss"]:
                if not hasattr(self.model,name):continue
                value=getattr(self.model,name)
                if not hasattr(value,"numpy"):continue
                actual=value.numpy();target=getattr(geometry_model,name)
                if actual.shape==target.shape:pass
                elif actual.ndim==target.ndim+1 and actual.shape[1:]==target.shape:actual=actual[0]
                else:raise ValueError(f"Swept model snapshot schema mismatch: {name} {actual.shape} {target.shape}")
                snapshot[name]={"max_template_difference":float(np.abs(actual-target).max(initial=0.)),"shape":list(actual.shape)}
                target[:]=actual
            from scipy.spatial.transform import Rotation
            newton=self.manager.get_model();scale=newton.shape_scale.numpy();transforms=newton.shape_transform.numpy()
            planar=[]
            for geom,shape in enumerate(mapping):
                if not 0<=int(shape)<len(newton.shape_source):continue
                mesh=newton.shape_source[int(shape)]
                if mesh is None or not hasattr(mesh,"vertices"):continue
                vertices=mesh.vertices.numpy() if hasattr(mesh.vertices,"numpy") else np.asarray(mesh.vertices)
                vertices=np.asarray(vertices,dtype=float)*scale[int(shape)]
                # USD triangulation may duplicate positions for UV seams.
                vertices=np.unique(vertices,axis=0)
                if len(vertices)<3:continue
                _,singular,_=np.linalg.svd(vertices-vertices.mean(0),full_matrices=False)
                if singular[-1]>1e-7:continue
                # Newton's MuJoCo template adds a non-physical apex to planar
                # meshes so MuJoCo can compile their convex hull. Audit the
                # actual rectangular surface with a +/-1um box instead.
                if len(vertices)!=4:raise ValueError(f"Unsupported non-rectangular planar collider in swept audit: {self.labels[geom]} ({len(vertices)} unique vertices)")
                edges=vertices[1:]-vertices[0];order=np.argsort(np.linalg.norm(edges,axis=1));a,b=edges[order[:2]]
                a/=np.linalg.norm(a);b/=np.linalg.norm(b)
                if abs(a@b)>1e-5:raise ValueError("Planar collider is not a rectangle")
                axes=np.column_stack([a,b,np.cross(a,b)]);projected=vertices@axes
                lo=projected.min(0);hi=projected.max(0);center=axes@((lo+hi)/2)
                transform=transforms[int(shape)];R=Rotation.from_quat(transform[3:]).as_matrix()
                size=np.maximum((hi-lo)/2,[1e-6,1e-6,1e-6])
                center_world=transform[:3]+R@center;quat=Rotation.from_matrix(R@axes).as_quat()
                install_box_geometry(geometry_model,geom,center_world,quat[[3,0,1,2]],size)
                planar.append({"label":self.labels[geom],"surface_half_extents_m":geometry_model.geom_size[geom].tolist(),
                    "maximum_surface_approximation_error_m":1e-6,
                    "audit_local_center":geometry_model.geom_pos[geom].tolist(),
                    "newton_shape_transform":transform.tolist(),"newton_source_vertices_scaled":vertices.tolist()})
            snapshot["actual_planar_surface_replacements"]=planar
            snapshot["audit_geometry_version"]=2
            snapshot["primitive_compiled_bounds_updated"]=True
            mj.mj_setConst(geometry_model,mj.MjData(geometry_model))
            mj.mj_saveModel(geometry_model,str(self.output/"swept_model.mjb"))
            (self.output/"swept_model_snapshot.json").write_text(json.dumps(snapshot,indent=2))
            self.sweep=SweptCollisionAudit(geometry_model,self.labels,self.allowed,self.output/"sweeps.jsonl")
            from .support_contact import SoleSupportClassifier
            self.support_classifier=SoleSupportClassifier(geometry_model)
            self.mujoco_geom_body=geometry_model.geom_bodyid.copy()
            self.sweep.contact_geometry=self.swept_contact_allowed
            self.sweep.contact_policy_version=self.support_classifier.version
        newton=self.manager.get_model();shape_body=newton.shape_body.numpy()
        self.geom_body=np.array([int(shape_body[int(s)]) if 0<=int(s)<len(shape_body) else -1 for s in mapping])
        # Read-only rigid-body state kept exclusively in the independent audit.
        targets={int(self.geom_body[i]) for i,label in enumerate(self.labels)
                 if "/TargetObject/" in label}
        if targets and (len(targets)!=1 or min(targets)<0):
            raise RuntimeError("TargetObject must be one free rigid body")
        self.target_body=next(iter(targets),None)
        self.body_com=newton.body_com.numpy();self.slip_count=0;self.slip_sum=0.;self.slip_max=0.
        self.shape_transforms=newton.shape_transform.numpy();self.geom_shapes=np.array(mapping);self.sweep_pose_error=0.
        self.sphere_geoms=np.flatnonzero(source.geom_type==int(mj.mjtGeom.mjGEOM_SPHERE))
        (self.output/"schema.json").write_text(json.dumps({
            "scope":"Independent evaluation only; not imported by controller",
            "contact_distance":"Actual MJWarp contact.dist: negative means penetration, meters",
            "force":"Actual mujoco_warp.contact_force with to_world_frame=True; first3 force N, last3 torque Nm",
            "geom_labels":self.labels,"contact_capacity":self.capacity,
            "physics_dt":float(self.manager.get_solver_dt()),
            "backend":"Isaac Lab3 / Newton SolverMuJoCo MJWarp","thresholds":"Raw baseline; task policy is frozen separately"},indent=2))

    @staticmethod
    def allowed(a,b):
        ra="/Robot/" in a;rb="/Robot/" in b
        if ra and rb:return False
        if not ra and not rb:return True
        robot,world=(a,b) if ra else (b,a)
        foot=("left_ankle_roll_link" in robot or "right_ankle_roll_link" in robot)
        support=any(x in world.lower() for x in ["floor","ground","stairs","terrain","platform"])
        hand=any(x in robot for x in ["wrist","hand","finger"])
        # FTP anatomical links. Only the right digits on the wall and the
        # left palm on the bottom count as intended FTP contact pairs.
        link=robot.split("/Robot/")[-1].split("/")[0]
        if link.startswith(("right_thumb_","right_index_","right_middle_","right_ring_","right_little_")) or link in ("right_base_link","right_palm_force_sensor"):
            return "/TargetObject/Wall" in world
        if link in ("left_base_link","left_palm_force_sensor"):
            return world.endswith("/TargetObject/Base")
        return (foot and support) or (hand and "TargetObject" in world)

    def sample(self,timestamp):
        wp=self.wp;n=int(wp.to_torch(self.data.nacon)[0].item())
        self.steps+=1;self.max_contacts=max(self.max_contacts,n)
        if n>=self.capacity:self.capacity_hit=True
        n=min(n,self.capacity);events=[];bad=False
        state=self.manager.get_state_0();poses=wp.to_torch(state.body_q).cpu().numpy();velocities=wp.to_torch(state.body_qd).cpu().numpy()
        xyz=poses[:,:3];quat=poses[:,3:];vec=quat[:,:3]
        com=xyz+self.body_com+2*(quat[:,3,None]*np.cross(vec,self.body_com)+np.cross(vec,np.cross(vec,self.body_com)))
        def point_velocity(geom,point):
            body=self.geom_body[geom]
            return np.zeros(3) if body<0 else velocities[body,:3]+np.cross(velocities[body,3:],point-com[body])
        if n:
            if self.support_classifier is not None:
                geom_positions=wp.to_torch(self.data.geom_xpos)[0].cpu().numpy()
                geom_rotations=wp.to_torch(self.data.geom_xmat)[0].cpu().numpy()
                body_rotations=wp.to_torch(self.data.xmat)[0].cpu().numpy()
            self.mjw.contact_force(self.model,self.data,self.ids[:n],True,self.forces[:n])
            distance=wp.to_torch(self.data.contact.dist)[:n].cpu().numpy()
            geom=wp.to_torch(self.data.contact.geom)[:n].cpu().numpy()
            forces=wp.to_torch(self.forces)[:n].cpu().numpy()
            position=wp.to_torch(self.data.contact.pos)[:n].cpu().numpy()
            frame=wp.to_torch(self.data.contact.frame)[:n].cpu().numpy().reshape(n,3,3)
            # Newton reports speculative nearby pairs. Only compact the log
            # when separation is positive AND all six wrench entries are zero.
            indices=np.flatnonzero(~(distance>0)|np.any(forces!=0,axis=1)) if self.compact else range(n)
            for i in indices:
                a,b=map(int,geom[i])
                if a<0 or b<0:continue
                label_a,label_b=self.labels[a],self.labels[b]
                penetration=max(0.,-float(distance[i]));force=float(np.linalg.norm(forces[i,:3]))
                self.maximum=max(self.maximum,penetration)
                allowed=self.allowed(label_a,label_b);support_info=None
                if allowed and ("/Robot/" in label_a or "/Robot/" in label_b):
                    robot,world=(label_a,label_b) if "/Robot/" in label_a else (label_b,label_a)
                    if "ankle_roll_link" in robot:
                        if self.support_classifier is not None:
                            foot,world_geom=(a,b) if "/Robot/" in label_a else (b,a)
                            normal_on_foot=frame[i,0]*(-1. if foot==a else 1.)
                            up=body_rotations[self.mujoco_geom_body[foot]].reshape(3,3)[:,2]
                            allowed,support_info=self.support_classifier.classify(foot,world_geom,position[i],normal_on_foot,
                                geom_positions,geom_rotations,up)
                        elif abs(float(frame[i,0,2]))<.7:allowed=False
                if not allowed:
                    self.maximum_unallowed=max(self.maximum_unallowed,penetration)
                    if penetration>.0005 or force>1.:bad=True
                key=" | ".join(sorted([label_a,label_b]))
                if key not in self.pairs:self.pairs[key]={"samples":0,"max_penetration":0.,"max_force":0.,"allowed":allowed}
                pair=self.pairs[key];pair["samples"]+=1;pair["max_penetration"]=max(pair["max_penetration"],penetration);pair["max_force"]=max(pair["max_force"],force)
                pair["allowed_contact_samples"]=pair.get("allowed_contact_samples",0)+int(allowed)
                pair["disallowed_contact_samples"]=pair.get("disallowed_contact_samples",0)+int(not allowed)
                pair["ever_disallowed"]=pair.get("ever_disallowed",False) or not allowed
                relative=point_velocity(a,position[i])-point_velocity(b,position[i]);normal=frame[i,0]
                tangent=relative-normal*np.dot(normal,relative);slip=float(np.linalg.norm(tangent))
                if force>5. and allowed:
                    self.slip_count+=1;self.slip_sum+=slip;self.slip_max=max(self.slip_max,slip)
                events.append({"a":label_a,"b":label_b,"distance_m":float(distance[i]),"penetration_m":penetration,
                    "force_world_N":forces[i,:3].tolist(),"torque_world_Nm":forces[i,3:].tolist(),"position_world":position[i].tolist(),
                    "normal_world":normal.tolist(),"relative_contact_velocity_world_mps":relative.tolist(),"tangential_slip_mps":slip,"allowed":allowed,
                    "support_classification":support_info})
        if bad:self.forbidden_steps+=1
        record={"timestamp":timestamp,"ncon":n,"contacts":events}
        if self.compact:
            record["ncon_raw"]=n
            record["ncon"]=len(events)
        if self.target_body is not None:
            record["object_pose_xyz_xyzw"]=poses[self.target_body].tolist()
        self.file.write(json.dumps(record)+"\n")
        if self.sweep:
            self.sweep.sample(wp.to_torch(self.data.qpos)[0].cpu().numpy(),timestamp)
            centers=self.sweep.previous_geoms[0]
            for geom in self.sphere_geoms:
                shape=int(self.geom_shapes[geom]);body=int(self.geom_body[geom]);local=self.shape_transforms[shape,:3]
                actual=local.copy()
                if body>=0:
                    v=quat[body,:3];actual=xyz[body]+local+2*(quat[body,3]*np.cross(v,local)+np.cross(v,np.cross(v,local)))
                self.sweep_pose_error=max(self.sweep_pose_error,float(np.linalg.norm(centers[geom]-actual)))

    def swept_contact_allowed(self,data,contact):
        a,b=map(int,contact.geom);label_a,label_b=self.labels[a],self.labels[b]
        allowed=self.allowed(label_a,label_b)
        robot=label_a if "/Robot/" in label_a else label_b
        if not allowed or "ankle_roll_link" not in robot:return allowed
        foot,world=(a,b) if "/Robot/" in label_a else (b,a)
        normal=np.asarray(contact.frame[:3])*(-1. if foot==a else 1.)
        up=data.xmat[self.mujoco_geom_body[foot]].reshape(3,3)[:,2]
        return self.support_classifier.classify(foot,world,contact.pos,normal,data.geom_xpos,data.geom_xmat,up)[0]

    def close(self):
        self.file.close()
        report={"steps":self.steps,"maximum_penetration_m":self.maximum,"maximum_unallowed_penetration_m":self.maximum_unallowed,
                "unallowed_contact_steps":self.forbidden_steps,"maximum_contacts":self.max_contacts,
                "contact_capacity_hit":self.capacity_hit,"pairs":self.pairs,
                "loaded_allowed_contact_slip_mps":{"samples":self.slip_count,"mean":self.slip_sum/self.slip_count if self.slip_count else None,"max":self.slip_max},
                "scope":"Actual contact reports, not full swept-volume/tunneling proof","audit_geometry_version":2,"omit_separated_zero_wrench":self.compact,
                "contact_policy_version":self.support_classifier.version if self.support_classifier is not None else 2}
        if self.sweep:
            report["swept_geometry"]=self.sweep.close()
            report["swept_geometry"]["maximum_sphere_pose_crosscheck_error_m"]=self.sweep_pose_error
            report["swept_geometry"]["runtime_geometry_pose_validated"]=self.sweep_pose_error<1e-5
        (self.output/"summary.json").write_text(json.dumps(report,indent=2))
        return report
