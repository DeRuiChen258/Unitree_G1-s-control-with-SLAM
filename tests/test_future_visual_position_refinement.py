import copy
import unittest
import numpy as np
import visual_control as native
import visual_navigation as nav
from visual_runtime.original_case_sequence import OriginalCaseStairSequence
from visual_runtime.wbc_source_reference import ROOT,SourceStairGait,source_posture


class FutureVisualPositionTests(unittest.TestCase):
    def fixture(self,far_edge=True):
        model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'))
        model.update(np.array([0.,0.,.77]),np.array([1.,0,0,0]),np.zeros(3),np.zeros(3),source_posture(model.names),np.zeros(29));state=model.state()
        terrain=nav.NavigationMap(-1.,-1.,.02,180,100)
        x,y=np.meshgrid(np.arange(0.,1.8 if far_edge else 1.08,.003),np.arange(-.4,.4,.003))
        z=np.where(x<.72,0.,np.where(x<1.16,.15,.30))
        terrain.update(np.ascontiguousarray(np.column_stack([x.ravel(),y.ravel(),z.ravel()]),np.float32),3.89)
        task=OriginalCaseStairSequence(.005,model.names,None);task.gait=SourceStairGait(state,0.,model.names)
        goals=[np.array([.28,.085,-.004]),np.array([.5,-.085,-.004]),np.array([1.,.085,.146])]
        decisions=[{}, {}, {'observed_tread':{'front_case_x_m':.78,'back_case_x_m':1.22,
            'observed_height_case_m':.15,'edge_bracket_width_m':[.05,.05]}}]
        task._publish(list(zip(goals,decisions)),0.,state);task.started=True;task.gait.engine.clock=3.9
        return task,model,state,terrain

    def test_latest_geometry_refines_only_next_unstarted_target_at_original_double_support(self):
        task,model,state,terrain=self.fixture();engine=task.gait.engine
        before=copy.deepcopy(engine.events);epoch=task.gait.epoch;clock=engine.clock;cfg=copy.deepcopy(task.gait.cfg)
        self.assertTrue(task._refine_next_position(state,model,terrain,3.9))
        self.assertAlmostEqual(task.goals[2][0],.94,delta=.015)
        for i in range(2):np.testing.assert_array_equal(engine.events[i][3],before[i][3])
        for old,new in zip(before,engine.events):self.assertEqual(old[:3],new[:3])
        self.assertEqual(task.gait.epoch,epoch);self.assertEqual(engine.clock,clock);self.assertEqual(task.gait.cfg,cfg)
        self.assertEqual(len(task.goals),3);self.assertEqual(task.position_updates[-1]['source_event_index'],2)
        oracle=task.gait.cls.__new__(task.gait.cls);oracle.__dict__=copy.deepcopy(engine.__dict__)
        oracle.preview=None;oracle.build_preview(task.preview_initial_state)
        for expected,actual in zip(oracle.preview,engine.preview):np.testing.assert_allclose(actual,expected,atol=1e-12)
        self.assertFalse(task._refine_next_position(state,model,terrain,3.95))

    def test_active_motion_target_cannot_be_rewritten(self):
        task,model,state,terrain=self.fixture();before=copy.deepcopy(task.gait.engine.events)
        task.gait.engine.clock=4.4
        self.assertFalse(task._refine_next_position(state,model,terrain,4.4))
        for old,new in zip(before,task.gait.engine.events):np.testing.assert_array_equal(old[3],new[3])

    def test_unknown_far_edge_does_not_refine_a_future_position(self):
        task,model,state,terrain=self.fixture(False);before=task.goals[2].copy()
        self.assertFalse(task._refine_next_position(state,model,terrain,3.9))
        np.testing.assert_array_equal(task.goals[2],before)
