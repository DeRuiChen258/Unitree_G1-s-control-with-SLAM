"""Original source torque parity and own-model boundary; no motion acceptance."""
import copy
import unittest
from types import SimpleNamespace
import numpy as np
import visual_control as native
from visual_runtime.original_case_executor import OriginalCaseExecutor
from visual_runtime.original_case_controller import OriginalCaseVisionController
from visual_runtime.wbc_source_reference import SourceStairGait,source_posture,ROOT


class OriginalExecutionTests(unittest.TestCase):
    def test_source_robot_model_is_owned_and_matches_the_case_fk(self):
        from visual_runtime.project_paths import original_robot_model
        source=original_robot_model().resolve()
        model=native.RigidModel(str(source));q=source_posture(model.names)
        c=OriginalCaseVisionController(model.names,np.max(abs(model.motor_limits()),axis=1),.005,source)
        packet={'timestamp':0.,'joint_pos':q,'joint_vel':np.zeros(29),'imu_acc':np.array([0.,0.,9.81]),
            'imu_gyro':np.zeros(3),'foot_contact':np.ones(2,np.int32),'foot_load':np.ones(2)*175.}
        command,row=c.update(packet)
        self.assertAlmostEqual(c.case_executor.robot.mass,35.112142,places=5)
        self.assertLess(row['own_case_fk_error_m'],1e-6)
        np.testing.assert_array_equal(command,c.case_executor.command()[c.to_sensor])
        with self.assertRaises(ValueError):OriginalCaseVisionController(model.names,np.ones(29)*100.,.005,'/tmp/arbitrary_scene.xml')

    def test_original_step_inverse_dynamics_and_apply_torque_match_direct_case(self):
        model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'));q=source_posture(model.names);zero=np.zeros(3)
        model.update(np.array([0.,0.,.77]),np.array([1.,0,0,0]),zero,zero,q,np.zeros(29));state=model.state()
        def executor():
            e=OriginalCaseExecutor(model.names,model.motor_limits(),.005)
            e.set_observation(np.array([0.,0.,.77]),np.array([1.,0,0,0]),zero,zero,q,np.zeros(29))
            return e
        ex=executor();g=SourceStairGait(state,0.,model.names,case_executor=ex)
        raw=np.ones(2,np.int32);loads=np.ones(2)*state.mass*9.81/2
        g.update(0.,state,raw,loads)
        self.assertTrue(g.begin_step(0,state.feet[0]+[.25,-.03,0.],g.frame,.005,state))
        direct=executor();direct.observe(g)
        oracle=g.cls.__new__(g.cls)
        for k,v in g.engine.__dict__.items():
            if k not in ['robot','solver']:setattr(oracle,k,copy.deepcopy(v))
        oracle.robot=direct.robot;oracle.solver=direct.solver_class(direct.robot,g.nominal.copy())
        oracle.solver.com_weight=g.cfg.get('com_weight',3.)
        for local_time in [0.,.01,.02,1.49,1.51,1.7,2.,2.3,2.5]:
            local=SimpleNamespace(time=local_time,com=g._local(state.com),vel=state.velocity@g.frame,
                torso=g.frame.T@state.torso,feet=g._local(state.feet),touch=raw.astype(bool),grf=np.column_stack([np.zeros((2,2)),loads]))
            oracle.step(local,0);g.update(.005+local_time,state,raw,loads)
            self.assertEqual(ex.qp['status_val'],direct.qp['status_val'])
            np.testing.assert_allclose(ex.command(),direct.command(),atol=1e-7,rtol=1e-8)
        self.assertTrue(np.isfinite(ex.command()).all())
        self.assertFalse(hasattr(ex.robot,'surface'));self.assertFalse(hasattr(ex.robot,'sections'))

    def test_only_estimated_observation_and_original_source_output_enter_gate(self):
        model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'));q=source_posture(model.names)
        c=OriginalCaseVisionController(model.names,np.max(abs(model.motor_limits()),axis=1),.005)
        packet={'timestamp':0.,'joint_pos':q,'joint_vel':np.zeros(29),'imu_acc':np.array([0.,0.,9.81]),
            'imu_gyro':np.zeros(3),'foot_contact':np.ones(2,np.int32),'foot_load':np.ones(2)*160.}
        command,row=c.update(packet)
        np.testing.assert_allclose(command,c.case_executor.command()[c.to_sensor],atol=0.)
        self.assertTrue(row['original_case_execution']);self.assertFalse(row['mpc_active'])
        self.assertFalse(hasattr(c,'policy_wbc'));self.assertLess(row['own_case_fk_error_m'],1e-6)
        self.assertEqual(row['sequence'],1);self.assertEqual(row['gate_status'],0)
        with self.assertRaises(ValueError):c.update({**packet,'timestamp':.005,'ground_truth':np.zeros(3)})
