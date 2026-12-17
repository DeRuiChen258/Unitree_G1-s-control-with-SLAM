import dataclasses
import inspect
import unittest
import numpy as np
import visual_control as native
from visual_runtime.terrain_geometry import observe_terrain_bands,TerrainBand
from visual_runtime.original_case_controller import OriginalCaseVisionController
from visual_runtime.wbc_source_reference import ROOT,source_posture
from test_observed_treads import observed_course
from visual_runtime.original_case_sequence import OriginalCaseStairSequence
from visual_runtime.wbc_source_reference import SourceStairGait
import visual_navigation as nav


class TerrainOnlyMpcTests(unittest.TestCase):
    def test_missing_middle_tread_cannot_be_replaced_with_a_farther_visible_tread(self):
        terrain=nav.NavigationMap(-1.,-1.,.04,130,80)
        x,y=np.meshgrid(np.arange(0.,2.2,.005),np.arange(-.4,.4,.005))
        z=np.select([x<.7,x<1.,x<1.3,x<1.6,x<1.9],[0.,.15,.30,.45,.60],0.)
        keep=~((x>=1.)&(x<1.3))
        terrain.update(np.ascontiguousarray(np.column_stack([x[keep],y[keep],z[keep]]),np.float32),1.)
        model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'));q=source_posture(model.names)
        model.update(np.array([0.,0.,.77]),np.array([1.,0,0,0]),np.zeros(3),np.zeros(3),q,np.zeros(29));state=model.state()
        task=OriginalCaseStairSequence(.005,model.names,None);task.gait=SourceStairGait(state,0.,model.names)
        task.goals=[np.array([.28,.085,-.004]),np.array([.50,-.085,-.004]),np.array([.85,.085,.146])]
        task.decisions=[{'observed_tread':{'front_case_x_m':.7,'back_case_x_m':1.,
            'observed_height_case_m':.15,'edge_bracket_width_m':[.05,.05]}}]
        self.assertEqual(task._new_treads(state,model,terrain,1.1,task.goals),[])

    def test_visual_terrain_message_cannot_change_control_pose_estimate(self):
        model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'));q=source_posture(model.names)
        controller=OriginalCaseVisionController(model.names,np.max(abs(model.motor_limits()),axis=1),.005)
        controller.update({'timestamp':0.,'joint_pos':q,'joint_vel':np.zeros(29),'imu_acc':np.array([0.,0.,9.81]),
            'imu_gyro':np.zeros(3),'foot_contact':np.ones(2,np.int32),'foot_load':np.ones(2)*160.})
        before=controller.estimator.state().position.copy();pose=np.eye(4);pose[:3,3]=[.1,.1,.1]
        controller.consume_vision({'timestamp':.005,'valid':True,'T_odom_base_vision':pose,
            'T_odom_base_predicted':np.eye(4),'skill':'jump'},.005)
        np.testing.assert_array_equal(controller.estimator.state().position,before)

    def test_terrain_observations_contain_only_geometry_and_are_immutable(self):
        terrain,frame,origin=observed_course()
        bands=observe_terrain_bands(terrain,frame,origin,.085,1.1)
        self.assertTrue(bands)
        self.assertAlmostEqual((bands[0].front_x_m+bands[0].back_x_m)/2,.94,delta=.025)
        self.assertEqual({f.name for f in dataclasses.fields(TerrainBand)},
            {'timestamp_s','section_y_m','front_x_m','back_x_m','height_m','front_bracket_m','back_bracket_m','back_is_boundary'})
        with self.assertRaises(dataclasses.FrozenInstanceError):bands[0].height_m=.9
        self.assertEqual(observe_terrain_bands(terrain,frame,origin,.085,1.6),())

    def test_original_mpc_scheduler_owns_task_intent_and_vision_cannot_select_skill(self):
        model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'));q=source_posture(model.names)
        controller=OriginalCaseVisionController(model.names,np.max(abs(model.motor_limits()),axis=1),.005)
        controller.vision={'goal_visible':True,'goal_position':[0.,0.,0.],'skill':'run','desired_speed':99.,'command':'jump'}
        packet={'timestamp':0.,'joint_pos':q,'joint_vel':np.zeros(29),'imu_acc':np.array([0.,0.,9.81]),
            'imu_gyro':np.zeros(3),'foot_contact':np.ones(2,np.int32),'foot_load':np.ones(2)*160.}
        command,row=controller.update(packet)
        self.assertEqual(row['mpc_project_skill'],'walk');self.assertEqual(row['vision_role'],'TERRAIN_GEOMETRY_ONLY')
        self.assertIsNone(row['goal_distance_m']);self.assertFalse(row['task_complete'])
        self.assertEqual(controller.mpc_project.scheduler.history[0].source,'task_instruction')
        self.assertEqual(controller.mpc_project.scheduler.history[0].reason_code,'USER_STAIR_TASK')
        self.assertTrue(inspect.getfile(type(controller.mpc_project.scheduler)).startswith(str(controller.mpc_project.source)))
        np.testing.assert_array_equal(command,controller.case_executor.command()[controller.to_sensor])
        controller.terrain_task.started=True;controller.mpc_project.scheduler.current='safe_stop'
        with self.assertRaisesRegex(RuntimeError,'Original MPC scheduler stopped'):
            controller.update({**packet,'timestamp':.005})
        self.assertEqual(controller.command_count,1)
