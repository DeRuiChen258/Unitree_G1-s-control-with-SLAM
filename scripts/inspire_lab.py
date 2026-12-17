"""Isaac Lab Newton articulation diagnostic with unpowered follower joints."""
import json
import argparse
from pathlib import Path
import numpy as np
import torch
import gymnasium as gym
from isaaclab.app import launch_simulation
from isaaclab.cli import load_external_tasks
from isaaclab_tasks.utils import resolve_task_config
from isaaclab.actuators import ImplicitActuatorCfg

ROOT=Path(__file__).resolve().parents[1]


def configure(cfg):
    mapping=json.loads((ROOT/'configs/inspire_joint_map.json').read_text())
    robot=cfg.scene.robot
    robot.spawn.usd_path=str(ROOT/'assets/generated/inspire/g1_ftp.usdc')
    for name,keys,kp,kd in [('fingers',mapping['hand_actuators'],6.,.12),
                            ('coupled',list(mapping['mimic']),0.,0.)]:
        robot.actuators[name]=ImplicitActuatorCfg(joint_names_expr=keys,stiffness=kp,damping=kd,
            effort_limit_sim=10.,velocity_limit_sim=1.,armature=.00035)
    # Start inside soft limits so reset cannot clamp each linked joint independently.
    start={k:.21 for k in mapping['hand_actuators']}
    start["right_thumb_1_joint"]=.95
    for k,rule in mapping['mimic'].items():
        start[k]=start[rule['joint']]*float(rule['multiplier'])+float(rule['offset'])
    cfg.scene.robot.init_state.joint_pos.update(start)
    return mapping


def configure_links():
    from isaaclab_newton.physics.newton_manager import NewtonManager
    solver=NewtonManager._solver
    eq=solver.mjw_model.eq_solref
    ref=eq.numpy().copy()
    mask=solver.mjc_eq_to_newton_mimic.numpy()>=0
    print("mimic",mask,ref)
    assert mask.sum()==12
    ref[mask]=[.003,1.]
    eq.assign(ref)


def main():
    load_external_tasks()
    task='Unitree-G1-29dof-Velocity'
    cfg,_=resolve_task_config(task,'rsl_rl_cfg_entry_point',play_mode=True,overrides=[])
    cfg.scene.num_envs=1
    from isaaclab.assets import AssetBaseCfg
    import isaaclab.sim as sim
    cfg.scene.terrain=None
    cfg.scene.local_floor=AssetBaseCfg(prim_path="/World/Floor",spawn=sim.CuboidCfg(size=(8.,8.,.1),collision_props=sim.CollisionPropertiesCfg()),init_state=AssetBaseCfg.InitialStateCfg(pos=(0.,0.,-.05)))
    cfg.sim.dt=.001
    cfg.sim.physics.solver_cfg.nconmax=512
    cfg.sim.physics.solver_cfg.njmax=2048
    cfg.sim.device='cuda:0'
    cfg.seed=702
    cfg.events.push_robot=None
    cfg.events.add_base_mass=None
    cfg.events.reset_robot_joints.params.update(velocity_range=(0.,0.),position_range=(1.,1.))
    cfg.events.reset_base.params.update(velocity_range={},pose_range={})
    parser=argparse.ArgumentParser()
    parser.add_argument('--balance',action='store_true')
    balance=parser.parse_args().balance
    if balance:
        from isaaclab.sensors import ImuCfg
        from visual_runtime.controller import StandingController
        cfg.scene.ego_imu=ImuCfg(prim_path="{ENV_REGEX_NS}/Robot/pelvis",update_period=0.)
        cfg.scene.contact_forces.update_period=cfg.sim.dt
        for actuator in cfg.scene.robot.actuators.values():
            actuator.stiffness=actuator.damping=0.
    mapping=configure(cfg)
    cfg.scene.robot.init_state.joint_pos.update(left_shoulder_roll_joint=.75,right_shoulder_roll_joint=-.75)
    if balance:
        import visual_control as native
        import re
        known=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"))
        nominal=np.zeros(29)
        for i,name in enumerate(known.names):
            for pattern,value in cfg.scene.robot.init_state.joint_pos.items():
                if re.fullmatch(pattern,name):nominal[i]=value
        known.update(np.zeros(3),np.array([1.,0,0,0]),np.zeros(3),np.zeros(3),nominal,np.zeros(29))
        standing_height=-float(known.state().feet[:,2].min())+.004
        cfg.scene.robot.init_state.pos=(0.,0.,standing_height)
    with launch_simulation(cfg,{'visualizer':'none','enable_cameras':False}):
        env=gym.make(task,cfg=cfg)
        try:
            env.reset()
            configure_links()
            scene=env.unwrapped.scene
            robot=scene['robot']
            names=robot.joint_names
            assert set(names)==set(mapping['body_joint_order']+mapping['hand_actuators']+list(mapping['mimic'])),names
            def tensor(v):
                return v.torch if hasattr(v,'torch') else v
            target=tensor(robot.data.default_joint_pos).clone()
            ids=[names.index(k) for k in mapping['hand_actuators']]
            trace=[]
            print("initial",dict(zip(names,target[0].tolist())))
            model=NewtonManager.get_model()
            angles=json.loads((ROOT/'configs/inspire_wrap_100.json').read_text())
            goal=target.new_tensor([angles.get(k,.21) for k in mapping['hand_actuators']])
            initial=target[:,ids].clone()
            steps=4000 if balance else 500
            heights=[]
            loads=[]
            if balance:
                body=mapping['body_joint_order']
                order=[names.index(k) for k in body]
                limits=tensor(robot.data.joint_effort_limits)[0,order].cpu().numpy()
                ctrl=StandingController(body,limits,.005)
                contacts=scene['contact_forces']
                foot,_=contacts.find_bodies(['left_ankle_roll_link','right_ankle_roll_link'],preserve_order=True)
                imu=scene['ego_imu']
                effort=torch.zeros_like(target)
            for i in range(steps):
                if balance and i%5==0:
                    def read(value):
                        return tensor(value)[0].cpu().numpy().copy()
                    load=read(contacts.data.net_normal_forces_w)[foot,2].clip(min=0.)
                    packet=dict(timestamp=i*cfg.sim.dt,joint_pos=read(robot.data.joint_pos)[order],
                                joint_vel=read(robot.data.joint_vel)[order],imu_acc=read(imu.data.lin_acc_b),
                                imu_gyro=read(imu.data.ang_vel_b),foot_load=load,foot_contact=load>5.)
                    command,_=ctrl.update(packet)
                    effort[:,order]=target.new_tensor(command)
                    robot.actuators.target_command.set_effort_index(value=effort)
                    loads.append(load.tolist())
                    if i%200==0:
                        print("control",i,ctrl.mode,load,read(robot.data.root_pos_w))
                u=min(i/350,1.)
                target[:,ids]=initial+(goal-initial)*u*u*(3-2*u)
                robot.actuators.target_command.set_position_index(value=target)
                scene.write_data_to_sim()
                env.unwrapped.sim.step(render=False)
                scene.update(cfg.sim.dt)
                heights.append(tensor(robot.data.root_pos_w)[0,2].clone())
                if i in (0,steps-1):
                    c=NewtonManager.get_contacts()
                    count=int(c.rigid_contact_count.numpy()[0])
                    bodies=model.shape_body.numpy()
                    labels=list(model.body_label)+["world"]
                    from collections import Counter
                    print("pairs",Counter((labels[bodies[a]],labels[bodies[b]]) for a,b in zip(c.rigid_contact_shape0.numpy()[:count],c.rigid_contact_shape1.numpy()[:count])))
                trace.append(tensor(robot.data.joint_pos)[0].clone())
            q=torch.stack(trace).cpu().numpy()
            err={}
            print("first",q[:4,-12:])
            print("peak step",np.argmax(abs(q[:,names.index("right_thumb_4_joint")]-.9487*q[:,names.index("right_thumb_3_joint")])))
            prefix='inspire_balance' if balance else 'inspire_lab'
            z=torch.stack(heights).cpu().numpy()
            np.savez(ROOT/'results/reports'/f'{prefix}.npz',q=q,height=z,loads=loads)
            for name,rule in mapping['mimic'].items():
                residual=q[:,names.index(name)]-float(rule['multiplier'])*q[:,names.index(rule['joint'])]-float(rule['offset'])
                err[name]=float(np.max(abs(residual)))
            report=dict(min_z=float(z.min()),steps=steps,qp_failures=ctrl.qp_failures if balance else None,target_rad=goal.tolist(),peak_final_error_rad=float(np.max(abs(q[-1,ids]-goal.cpu().numpy()))),final_positions=dict(zip(names,q[-1].tolist())),solref=eq.numpy().tolist(),joints=names,peak_residual_rad=err,final_active_rad=q[-1,ids].tolist(),
                        final_root_z=float(tensor(robot.data.root_pos_w)[0,2]))
            print(report)
            (ROOT/'results/reports'/f'{prefix}.json').write_text(json.dumps(report,indent=2))
        finally:
            env.close()


if __name__=='__main__':
    main()
