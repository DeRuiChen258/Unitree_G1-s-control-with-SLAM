"""Independent geometry audit between real physics states; never actuates."""
import json
from pathlib import Path
import time
import mujoco as mj
import numpy as np


def install_box_geometry(model,geom,center,quat,half_extents):
    """Update an audit-only primitive including its compiled collision bounds."""
    center=np.asarray(center);quat=np.asarray(quat);size=np.asarray(half_extents)
    if center.shape!=(3,) or quat.shape!=(4,) or size.shape!=(3,) or not np.isfinite(np.r_[center,quat,size]).all() or (size<=0).any() or abs(quat@quat-1.)>1e-6:
        raise ValueError("Independent box geometry schema")
    model.geom_type[geom]=int(mj.mjtGeom.mjGEOM_BOX);model.geom_dataid[geom]=-1
    model.geom_pos[geom]=center;model.geom_quat[geom]=quat;model.geom_size[geom]=size
    model.geom_aabb[geom,:3]=0.;model.geom_aabb[geom,3:]=size
    model.geom_rbound[geom]=np.linalg.norm(size)


class SweptCollisionAudit:
    def __init__(self,model,labels,allowed,output,spacing=.0025,max_subdivisions=64,contact_geometry=None,contact_policy_version=0):
        self.model=model;self.data=mj.MjData(model);self.labels=labels;self.allowed=allowed
        self.spacing=spacing;self.cap=max_subdivisions;self.previous=None;self.previous_geoms=None
        self.output=Path(output);self.file=self.output.open("x")
        self.steps=0;self.samples=0;self.coverage_gaps=0;self.forbidden_steps=0;self.max_penetration=0.;self.wall_ms=0.
        self.contact_geometry=contact_geometry;self.contact_policy_version=contact_policy_version

    def pose(self,q):
        self.data.qpos[:]=q;mj.mj_fwdPosition(self.model,self.data)
        return self.data.geom_xpos.copy(),self.data.geom_xmat.copy()

    def sample(self,q,timestamp):
        start=time.perf_counter();q=np.array(q,dtype=float,copy=True)
        if q.shape!=(self.model.nq,) or not np.isfinite(q).all():raise ValueError("swept audit actual qpos schema")
        geometry=self.pose(q);self.steps+=1;alerts=[]
        if self.previous is not None:
            centers,rotations=geometry;prior_centers,prior_rotations=self.previous_geoms
            # Translation plus a conservative rotation chord bound per geom.
            rotation_change=np.linalg.norm((rotations-prior_rotations).reshape(-1,3,3),axis=(1,2))
            displacement=np.linalg.norm(centers-prior_centers,axis=1)+rotation_change*self.model.geom_rbound
            requested=max(1,int(np.ceil(displacement.max(initial=0.)/self.spacing)))
            subdivisions=min(self.cap,requested)
            if requested>self.cap:
                self.coverage_gaps+=1;alerts.append({"kind":"sampling_capacity_exceeded","requested":requested,"capacity":self.cap})
            tangent=np.zeros(self.model.nv);mj.mj_differentiatePos(self.model,tangent,1.,self.previous,q)
            forbidden=False
            for i in range(1,subdivisions):
                fraction=i/subdivisions;interpolated=self.previous.copy()
                mj.mj_integratePos(self.model,interpolated,tangent,fraction);self.pose(interpolated);self.samples+=1
                for contact in self.data.contact:
                    depth=max(0.,-float(contact.dist));self.max_penetration=max(self.max_penetration,depth)
                    a,b=map(int,contact.geom);allowed=self.allowed(self.labels[a],self.labels[b])
                    if allowed and self.contact_geometry is not None:allowed=bool(self.contact_geometry(self.data,contact))
                    if (not allowed and depth>.0005) or (allowed and depth>.004):
                        forbidden=forbidden or not allowed
                        alerts.append({"kind":"intermediate_overlap","fraction":fraction,"a":self.labels[a],"b":self.labels[b],
                            "penetration_m":depth,"allowed":allowed})
            if forbidden:self.forbidden_steps+=1
        self.previous=q;self.previous_geoms=geometry
        if alerts:self.file.write(json.dumps({"timestamp":timestamp,"alerts":alerts})+"\n");self.file.flush()
        self.wall_ms+=(time.perf_counter()-start)*1000

    def close(self):
        self.file.close()
        report={"steps":self.steps,"intermediate_samples":self.samples,"coverage_gap_steps":self.coverage_gaps,
            "forbidden_intermediate_overlap_steps":self.forbidden_steps,"maximum_intermediate_penetration_m":self.max_penetration,
            "sample_spacing_bound_m":self.spacing,"maximum_subdivisions":self.cap,"total_wall_ms":self.wall_ms,
            "contact_policy_version":self.contact_policy_version,
            "scope":"Sampled geodesic joint-state swept collision check between actual integrator states; not a mathematical continuous-collision proof. Coverage gaps prevent acceptance."}
        self.output.with_suffix(".summary.json").write_text(json.dumps(report,indent=2));return report
