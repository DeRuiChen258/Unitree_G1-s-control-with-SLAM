"""Read-only every-physics-step audit for the original InstinctMJ simulation.

Capsule/heightfield sole classification is explicitly pending; raw contact
records and self-contact detection cannot be mistaken for full acceptance.
"""
import json
from pathlib import Path
import numpy as np


class InstinctMjAudit:
    def __init__(self,sim,output,velocity_by_name,effort_by_name):
        import mujoco as mj
        import mujoco_warp as mjw
        import warp as wp
        from evaluation.joints import JointLimitAudit
        self.sim=sim;self.mj=mj;self.mjw=mjw;self.wp=wp;self.m=sim.mj_model;self.d=sim.wp_data
        self.output=Path(output);self.output.mkdir()
        self.stream=(self.output/'physics.jsonl').open('x')
        joints=[i for i in range(self.m.njnt) if int(self.m.jnt_type[i])==int(mj.mjtJoint.mjJNT_HINGE)]
        self.names=[mj.mj_id2name(self.m,mj.mjtObj.mjOBJ_JOINT,i).rsplit('/',1)[-1] for i in joints]
        self.qadr=self.m.jnt_qposadr[joints];self.vadr=self.m.jnt_dofadr[joints]
        self.limits=JointLimitAudit(self.names,self.m.jnt_range[joints],
            [velocity_by_name[n] for n in self.names],[effort_by_name[n] for n in self.names],.001)
        roots=[i for i in range(self.m.njnt) if int(self.m.jnt_type[i])==int(mj.mjtJoint.mjJNT_FREE)]
        if len(roots)!=1:raise ValueError('Single robot free-root audit required')
        self.root=int(self.m.jnt_bodyid[roots[0]]);self.root_q=int(self.m.jnt_qposadr[roots[0]])
        self.robot_geoms=set(np.flatnonzero(self.m.body_rootid[self.m.geom_bodyid]==self.root))
        self.feet={i for i in range(self.m.nbody) if (mj.mj_id2name(self.m,mj.mjtObj.mjOBJ_BODY,i) or '').rsplit('/',1)[-1]
            in ['left_ankle_roll_link','right_ankle_roll_link']}
        if len(self.feet)!=2:raise ValueError('Two named physical feet required')
        cap=int(self.d.naconmax);self.ids=wp.array(np.arange(cap,dtype=np.int32),dtype=wp.int32,device=self.d.nacon.device)
        self.forces=wp.zeros(cap,dtype=wp.spatial_vector,device=self.d.nacon.device)
        self.steps=0;self.max_pen=0.;self.self_steps=0;self.other_body_steps=0;self.max_tilt=0.;self.capacity_hit=False
        self.external_force_peak=0.
        mj.mj_saveModel(self.m,str(self.output/'model.mjb'))
        schema={'joint_names':self.names,'root_body':mj.mj_id2name(self.m,mj.mjtObj.mjOBJ_BODY,self.root),
            'geom_body_names':[mj.mj_id2name(self.m,mj.mjtObj.mjOBJ_BODY,int(b)) for b in self.m.geom_bodyid],
            'geom_types':self.m.geom_type.tolist(),'classification':'Capsule sole and heightfield edge classification pending. No full physics PASS.',
            'source':'Actual original MJWarp integrator state/constraint contacts, evaluator only, never returned to policy'}
        (self.output/'schema.json').write_text(json.dumps(schema,indent=2)+'\n')

    def sample(self):
        self.steps+=1;d=self.d;m=self.m
        q=d.qpos.numpy()[0];dq=d.qvel.numpy()[0]
        torque=d.qfrc_actuator.numpy()[0,self.vadr]+d.qfrc_applied.numpy()[0,self.vadr]
        t=self.steps*float(m.opt.timestep)
        self.limits.sample(t,q[self.qadr],dq[self.vadr],torque)
        quat=q[self.root_q+3:self.root_q+7];tilt=float(np.arccos(np.clip(1.-2*(quat[1]**2+quat[2]**2),-1.,1.)))
        self.max_tilt=max(self.max_tilt,tilt)
        n=int(d.nacon.numpy()[0]);self.capacity_hit|=n>=int(d.naconmax)
        if n>int(d.naconmax):raise RuntimeError('Original MJWarp contact capacity exceeded')
        contacts=[];self_bad=False;body_bad=False
        if n:
            self.mjw.contact_force(self.sim.wp_model,d,self.ids[:n],True,self.forces[:n])
            geoms=d.contact.geom.numpy()[:n];dist=d.contact.dist.numpy()[:n];forces=self.forces.numpy()[:n]
            pos=d.contact.pos.numpy()[:n];normal=d.contact.frame.numpy()[:n].reshape(n,3,3)[:,0]
            for i,((a,b),distance,force) in enumerate(zip(geoms,dist,forces)):
                a,b=int(a),int(b)
                if min(a,b)<0:continue
                pen=max(0.,-float(distance));self.max_pen=max(self.max_pen,pen)
                loaded=pen>.0005 or np.linalg.norm(force[:3])>1.
                ra,rb=a in self.robot_geoms,b in self.robot_geoms
                self_bad|=bool(loaded and ra and rb)
                body_bad|=bool(loaded and ra!=rb and int(m.geom_bodyid[a if ra else b]) not in self.feet)
                contacts.append({'geoms':[a,b],'penetration_m':pen,'force_world_N':force[:3].tolist(),
                    'position_world':pos[i].tolist(),'normal_world':normal[i].tolist(),
                    'self_contact':bool(ra and rb),'sole_geometry_classification':'PENDING'})
        self.self_steps+=self_bad;self.other_body_steps+=body_bad
        external=float(np.max(np.abs(d.xfrc_applied.numpy()),initial=0.));self.external_force_peak=max(self.external_force_peak,external)
        row={'timestamp':t,'root_position_world':q[self.root_q:self.root_q+3].tolist(),
            'root_quaternion_wxyz':quat.tolist(),'tilt_rad':tilt,'joint_position':q[self.qadr].tolist(),
            'joint_velocity':dq[self.vadr].tolist(),'actual_actuator_torque':torque.tolist(),
            'self_contact':bool(self_bad),'nonfoot_world_contact':bool(body_bad),'external_body_force_peak':external,'contacts':contacts}
        self.stream.write(json.dumps(row,allow_nan=False,separators=(',',':'))+'\n')

    def close(self):
        self.stream.close()
        r={'scope':'Every original MJWarp physics step; raw contacts and joint limits. Sole/heightfield support and swept audit remain incomplete.',
            'physics_steps':self.steps,'joint_limits':self.limits.summary(),'maximum_penetration_m':self.max_pen,
            'self_contact_steps':self.self_steps,'nonfoot_world_contact_steps':self.other_body_steps,'max_tilt_rad':self.max_tilt,
            'contact_capacity_hit':self.capacity_hit,'external_body_force_peak':self.external_force_peak,
            'full_physics_acceptance':False,'sole_classification_status':'PENDING_CAPSULE_HEIGHTFIELD_REVIEW','swept_audit':False}
        (self.output/'summary.json').write_text(json.dumps(r,indent=2)+'\n');return r
