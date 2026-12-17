"""Measured residuals may change only future positions, never source clocks."""
import copy
from types import SimpleNamespace
import unittest
from unittest.mock import Mock
import numpy as np
import visual_control as native
from visual_runtime.landing_offset import observe_landing_residual
from visual_runtime.terrain_geometry import DepthEdge
from visual_runtime.original_case_sequence import OriginalCaseStairSequence
from visual_runtime.original_case_controller import OriginalCaseVisionController
from visual_runtime.wbc_source_reference import ROOT
import test_future_visual_position_refinement as future_tests
import test_landing_position_calibration as position_tests


def edge(timestamp=1.1):
    return DepthEdge(timestamp,(1.,-.3,.3),(1.,.3,.3),.15,.008,160,1)


class DynamicLandingTests(unittest.TestCase):
    def test_camera_centre_minus_same_frame_sole_in_rotated_translated_frame(self):
        angle=.4;frame=np.array([[np.cos(angle),-np.sin(angle),0.],[np.sin(angle),np.cos(angle),0.],[0,0,1.]])
        origin=np.array([2.,-1.,.2]);e=edge();a=frame@e.endpoint_a_m+origin;b=frame@e.endpoint_b_m+origin
        measured=DepthEdge(1.1,tuple(a),tuple(b),.35,.008,160,1)
        r=observe_landing_residual((measured,),frame,origin,frame@np.array([.81,.085,.3])+origin,1.,180.,.3,1.1)
        self.assertAlmostEqual(r.centre_case_x_m,.85,places=10)
        self.assertAlmostEqual(r.centre_minus_foot_m,.04,places=10)
        for edges,foot,up,load,stamp in [((),[.81,.085,.3],1.,180.,1.1),
                ((e,),[.81,.085,.3],1.,180.,1.2),((e,),[.81,.085,.3],.95,180.,1.1),
                ((e,),[.81,.085,.3],1.,10.,1.1),((e,),[.81,.5,.3],1.,180.,1.1)]:
            self.assertIsNone(observe_landing_residual(edges,np.eye(3),np.zeros(3),np.array(foot),up,load,.3,stamp))

    def test_dynamic_update_is_bounded_and_does_not_accumulate_duplicate_measurements(self):
        task=OriginalCaseStairSequence(.005,[],None,.05,True);task.started=True;task.depth_edges=(edge(),)
        events=[(0.,1.,0,np.array([.90,.085,.296]))]
        engine=SimpleNamespace(events=events,clock_delay=0.,plan=lambda clock:(None,None))
        task.gait=SimpleNamespace(engine=engine,frame=np.eye(3),origin=np.zeros(3),epoch=0.)
        task.decisions=[{'observed_tread':{'source_descending_transition':True,'front_case_x_m':.7,'back_case_x_m':1.},
            'landing_position_compensation':{'applied_forward_m':.05}}]
        sample={'timestamp':1.1,'feet':np.array([[.81,.085,.3],[.51,-.085,.45]]),
            'up':np.ones(2),'loads':np.ones(2)*180.,'contacts':np.ones(2,np.int32)}
        before=copy.deepcopy(events);update=task.observe_landing_geometry(sample,1.12)
        self.assertTrue(update['offset_updated']);self.assertAlmostEqual(task.landing_forward_offset_m,.09,places=10)
        np.testing.assert_allclose(task.landing_offsets_by_side,[.09,.05],atol=1e-12)
        self.assertEqual(task.offset_revision,1);self.assertEqual(task.gait.epoch,0.)
        self.assertEqual(events[0][:3],before[0][:3]);np.testing.assert_array_equal(events[0][3],before[0][3])
        self.assertIsNone(task.observe_landing_geometry(sample,1.15));self.assertEqual(task.offset_revision,1)
        self.assertIsNone(task.observe_landing_geometry(sample,2.));self.assertEqual(task.offset_revision,1)
        task.landing_offsets_by_side[1]=.03;task.landing_forward_offset_m=.03
        sample['timestamp']=1.18;task.depth_edges=(edge(1.18),)
        unchanged=task.observe_landing_geometry(sample,1.19)
        self.assertFalse(unchanged['offset_updated']);self.assertAlmostEqual(unchanged['forward_offset_m'],.09,places=10)
        np.testing.assert_allclose(unchanged['forward_offsets_by_side_m'],[.09,.03],atol=1e-12)

    def test_original_rear_foot_unloading_does_not_hide_a_valid_landed_foot_measurement(self):
        task=OriginalCaseStairSequence(.005,[],None,.04,True);task.started=True;task.depth_edges=(edge(),)
        engine=SimpleNamespace(events=[(0.,1.,0,np.array([.89,.085,.296]))],clock_delay=0.,plan=lambda clock:(None,None))
        task.gait=SimpleNamespace(engine=engine,frame=np.eye(3),origin=np.zeros(3),epoch=0.)
        task.decisions=[{'observed_tread':{'source_descending_transition':True,'front_case_x_m':.7,'back_case_x_m':1.},
            'landing_position_compensation':{'applied_forward_m':.04}}]
        sample={'timestamp':1.1,'feet':np.array([[.81,.085,.3],[.51,-.085,.45]]),
            'up':np.ones(2),'loads':np.array([180.,0.]),'contacts':np.array([1,0],np.int32)}
        update=task.observe_landing_geometry(sample,1.12)
        self.assertTrue(update['offset_updated']);self.assertAlmostEqual(task.landing_forward_offset_m,.08,places=10)
        task.landing_residual_samples.clear();sample['contacts']=np.array([0,1],np.int32)
        self.assertIsNone(task.observe_landing_geometry(sample,1.12))

    def test_dynamic_reference_offset_is_bounded_by_observed_tread_width(self):
        task=OriginalCaseStairSequence(.005,[],None,.14,True);task.started=True;task.depth_edges=(edge(),)
        engine=SimpleNamespace(events=[(0.,1.,0,np.array([.99,.085,.296]))],clock_delay=0.,plan=lambda clock:(None,None))
        task.gait=SimpleNamespace(engine=engine,frame=np.eye(3),origin=np.zeros(3),epoch=0.)
        task.decisions=[{'observed_tread':{'source_descending_transition':True,'front_case_x_m':.7,'back_case_x_m':1.},
            'landing_position_compensation':{'applied_forward_m':.14}}]
        sample={'timestamp':1.1,'feet':np.array([[.81,.085,.3],[.51,-.085,.45]]),
            'up':np.ones(2),'loads':np.array([180.,0.]),'contacts':np.array([1,0],np.int32)}
        update=task.observe_landing_geometry(sample,1.12)
        self.assertAlmostEqual(update['forward_offset_m'],.15,places=10)
        self.assertAlmostEqual(update['reference_offset_bound_m'],.15,places=10)
        self.assertAlmostEqual(task.landing_offsets_by_side[1],.14,places=10)
        task.landing_residual_samples.clear()
        sample['contacts']=np.array([1,0],np.int32);engine.plan=lambda clock:(None,object())
        self.assertIsNone(task.observe_landing_geometry(sample,1.12))

    def test_new_revision_refreshes_next_unstarted_position_but_never_active_event(self):
        task,model,state,terrain=future_tests.FutureVisualPositionTests().fixture()
        task.refined_events.add(2);task.refined_offset_revision[2]=0;task.offset_revision=1
        before=copy.deepcopy(task.gait.engine.events)
        self.assertTrue(task._refine_next_position(state,model,terrain,3.9))
        self.assertEqual(task.refined_offset_revision[2],1)
        self.assertFalse(task._refine_next_position(state,model,terrain,3.95))
        self.assertEqual([e[:3] for e in task.gait.engine.events],[e[:3] for e in before])
        task.offset_revision=2;task.gait.engine.clock=4.4;active=copy.deepcopy(task.gait.engine.events)
        self.assertFalse(task._refine_next_position(state,model,terrain,4.4))
        for expected,actual in zip(active,task.gait.engine.events):np.testing.assert_array_equal(actual[3],expected[3])

    def test_other_foot_revision_cannot_rewrite_an_already_refined_next_target(self):
        task,model,state,terrain=future_tests.FutureVisualPositionTests().fixture()
        task.dynamic_landing_compensation=True;task.refined_events.add(2);task.refined_offset_revision[2]=0
        task.offset_revision=1;task.offset_revisions_by_side[1]=1
        before=copy.deepcopy(task.gait.engine.events)
        self.assertFalse(task._refine_next_position(state,model,terrain,3.9))
        for expected,actual in zip(before,task.gait.engine.events):np.testing.assert_array_equal(actual[3],expected[3])
        task.offset_revisions_by_side[0]=1
        self.assertTrue(task._refine_next_position(state,model,terrain,3.9))

    def test_late_camera_uses_paired_encoder_sample_and_does_not_write_pose(self):
        model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'))
        c=OriginalCaseVisionController(model.names,np.max(abs(model.motor_limits()),axis=1),.005,dynamic_landing_compensation=True)
        sample={'timestamp':1.,'feet':np.zeros((2,3)),'up':np.ones(2),'loads':np.ones(2)*180.,'contacts':np.ones(2,np.int32)}
        c.camera_proprio_history.append(sample);c.terrain_task.observe_landing_geometry=Mock(return_value=None)
        before=c.estimator.state().position.copy()
        c.consume_vision({'timestamp':1.,'valid':False,'precise_terrain_edges':True,'terrain_depth_edges':[]},1.1)
        c.terrain_task.observe_landing_geometry.assert_called_once_with(sample,1.1)
        c.consume_vision({'timestamp':1.02,'valid':False,'precise_terrain_edges':True,'terrain_depth_edges':[]},1.12)
        self.assertEqual(c.terrain_task.observe_landing_geometry.call_count,1)
        np.testing.assert_array_equal(c.estimator.state().position,before)

    def test_negative_residual_can_move_reference_back_without_changing_lanes(self):
        model,state,task,terrain=position_tests.LandingPositionCalibrationTests().setup_geometry();task.landing_forward_offset_m=-.025
        goal,decision=task._observed_goal(np.array([.85,.085,.3]),0,state,model,terrain,1.1,{'source_descending_transition':True})
        self.assertLess(decision['landing_position_compensation']['applied_forward_m'],0.)
        self.assertAlmostEqual(goal[1],.085,places=10)


if __name__=='__main__':unittest.main()
