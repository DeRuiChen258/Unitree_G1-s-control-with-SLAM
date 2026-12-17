"""Unchanged case inverse dynamics and apply(), on owned sensor-derived FK.

No simulator, course, surface sampler or robot command interface is accepted.
Original apply() writes only this private model's numerical ctrl buffer; the
outer command gate remains the only route to the real simulation actuators.
"""
import ast
import copy
import json
from pathlib import Path
from types import SimpleNamespace
import time
import numpy as np
import mujoco as mj
from scipy import sparse
from scipy.spatial.transform import Rotation
from .wbc_source_reference import ROOT,source_components,_TaskCapture
from .controller import known_robot_model_path


class _ObservedOsqp:
    def __init__(self,actual,owner):self.actual=actual;self.owner=owner
    def setup(self,**kwargs):
        self.problem={k:kwargs[k].copy() for k in ['P','q','A','l','u']}
        return self.actual.setup(**kwargs)
    def solve(self,**kwargs):
        start=time.perf_counter();result=self.actual.solve(**kwargs);p=self.problem
        residual=p['A']@result.x if result.x is not None else np.full(len(p['l']),np.nan)
        violation=float(max(0.,np.max(p['l']-residual),np.max(residual-p['u']))) if np.isfinite(residual).all() else None
        self.owner.qp={'status':result.info.status,'status_val':int(result.info.status_val),'iterations':int(result.info.iter),
            'wall_ms':(time.perf_counter()-start)*1000,'constraint_violation':violation,
            'floating_dynamics_residual':float(np.max(abs(residual[:6]-p['l'][:6]))) if np.isfinite(residual).all() else None}
        self.owner.problem=p
        return result


def _original_execution_classes(owner):
    cls,config,_=source_components()  # Hash-verifies the complete pinned case.
    namespace=dict(cls.plan.__globals__);namespace['mj']=mj
    real_osqp=namespace['osqp']
    namespace['osqp']=SimpleNamespace(OSQP=lambda:_ObservedOsqp(real_osqp.OSQP(),owner))
    directory=Path(cls.plan.__code__.co_filename).parent
    tree=ast.parse((directory/'inverse_dynamics.py').read_text())
    nodes=[n for n in tree.body if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name in ['rotation_error','InverseDynamics']]
    exec(compile(ast.Module(body=nodes,type_ignores=[]),str(directory/'inverse_dynamics.py'),'exec'),namespace)
    robot_tree=ast.parse((directory/'robot.py').read_text())
    robot=next(n for n in robot_tree.body if isinstance(n,ast.ClassDef) and n.name=='Robot')
    robot.body=[n for n in robot.body if isinstance(n,ast.FunctionDef) and n.name in ['apply','jac','sole']]
    namespace['SOLE']=np.array([.035,0.,-.035])
    exec(compile(ast.Module(body=[robot],type_ignores=[]),str(directory/'robot.py'),'exec'),namespace)
    return namespace['InverseDynamics'],namespace['Robot'],config


class _ExecutingCapture(_TaskCapture):
    def __init__(self,executor):object.__setattr__(self,'executor',executor)
    def __setattr__(self,name,value):
        if name in ['executor','com','feet','contacts']:object.__setattr__(self,name,value)
        else:setattr(self.executor.solver,name,value)
    def __getattr__(self,name):return getattr(self.executor.solver,name)
    def solve(self,state,com,feet,contacts):
        super().solve(state,com,feet,contacts)
        before=self.executor.solver.failures
        torque=self.executor.solver.solve(state,com,feet,contacts)
        if self.executor.solver.failures!=before:
            raise RuntimeError('Original case QP failed; its cached torque is not executed')
        return torque


class OriginalCaseExecutor:
    def __init__(self,names,limits,dt,model_path=None):
        self.qp={};self.problem=None;solver_class,robot_class,config=_original_execution_classes(self)
        robot=robot_class.__new__(robot_class)
        robot.model=mj.MjModel.from_xml_path(str(known_robot_model_path(model_path)))
        robot.model.opt.timestep=float(dt)
        robot.data=mj.MjData(robot.model);robot.dt=float(dt)
        robot.joints=robot.model.actuator_trnid[:,0];robot.qi=robot.model.jnt_qposadr[robot.joints];robot.vi=robot.model.jnt_dofadr[robot.joints]
        robot.names=[robot.model.joint(int(j)).name for j in robot.joints]
        if robot.names!=list(names) or robot.model.nv!=35 or robot.model.nu!=29:raise ValueError('Original case own-model ABI')
        if abs(dt-.005)>1e-12:raise ValueError('Original case preserves its5ms control period')
        robot.feet=[robot.model.body(side+'_ankle_roll_link').id for side in ['left','right']]
        robot.root=robot.model.body('pelvis').id;robot.torso=robot.model.body('torso_link').id
        robot.mass=float(robot.model.body_mass.sum());robot.joint_limits=robot.model.jnt_range[robot.joints].copy()
        robot.motor_limits=np.asarray(limits,float).copy()
        robot.velocity_limits=np.array([20. if 'knee' in n or 'hip' in n else 25. for n in robot.names])
        robot.configuration={'terrain_controller':'alternating_stairs','alternating_stairs':copy.deepcopy(config['alternating_stairs'])}
        if robot.configuration['alternating_stairs'].get('measured_contact_patch',False):raise ValueError('Case requires a surface interface; no privileged sampler is provided')
        self.robot=robot;self.solver_class=solver_class;self.solver=None;self.observation=None
        self.frame=np.eye(3);self.origin=np.zeros(3);self.gait_bound=False

    def set_observation(self,position,quaternion,velocity,gyro,q,dq):
        values=[np.asarray(x,float).copy() for x in [position,quaternion,velocity,gyro,q,dq]]
        if [x.shape for x in values]!=[(3,),(4,),(3,),(3,),(29,),(29,)] or not all(np.isfinite(x).all() for x in values):raise ValueError('Original case accepts finite proprioception/estimated pose only')
        self.observation=values

    def observe(self,gait=None):
        if self.observation is None:raise RuntimeError('No estimated observation for original case')
        if gait is not None:self.frame=gait.frame.copy();self.origin=gait.origin.copy()
        position,quaternion,velocity,gyro,q,dq=self.observation;r=self.robot
        rotation=self.frame.T@Rotation.from_quat(quaternion[[1,2,3,0]]).as_matrix()
        xyzw=Rotation.from_matrix(rotation).as_quat()
        r.data.qpos[:3]=self.frame.T@(position-self.origin);r.data.qpos[3:7]=xyzw[[3,0,1,2]]
        r.data.qpos[r.qi]=q;r.data.qvel[:3]=self.frame.T@velocity;r.data.qvel[3:6]=gyro;r.data.qvel[r.vi]=dq
        # Own robot FK/dynamics only. No collision/contact construction, terrain
        # queries, integration or access to the actual simulator is performed.
        mj.mj_kinematics(r.model,r.data);mj.mj_comPos(r.model,r.data);mj.mj_tendon(r.model,r.data);mj.mj_transmission(r.model,r.data)
        mj.mj_crb(r.model,r.data);mj.mj_factorM(r.model,r.data);mj.mj_fwdVelocity(r.model,r.data)

    def bind(self,gait,posture):
        self.observe(gait)
        if not self.gait_bound:
            self.solver=self.solver_class(self.robot,np.asarray(posture).copy())
            self.solver.com_weight=gait.cfg.get('com_weight',3.)
            self.gait_bound=True
        return _ExecutingCapture(self),self.robot

    def standing(self,state,nominal,raw,loads,now):
        if self.solver is None:
            self.frame=Rotation.from_euler('z',np.arctan2(state.torso[1,0],state.torso[0,0])).as_matrix()
            self.origin=np.r_[self.observation[0][:2],state.feet[:,2].mean()]
            self.solver=self.solver_class(self.robot,nominal)
            self.solver.com_weight=self.robot.configuration['alternating_stairs'].get('com_weight',3.)
        self.observe();local=SimpleNamespace(time=now,com=self.frame.T@(state.com-self.origin),vel=self.frame.T@state.velocity,
            torso=self.frame.T@state.torso,feet=(state.feet-self.origin)@self.frame)
        before=self.solver.failures
        torque=self.solver.solve(local,local.com,[(p,np.eye(3)) for p in local.feet],np.asarray(raw,bool))
        if self.solver.failures!=before:raise RuntimeError('Original case standing QP failed; cached torque rejected')
        self.robot.apply(torque)

    def command(self):return self.robot.data.ctrl.copy()
