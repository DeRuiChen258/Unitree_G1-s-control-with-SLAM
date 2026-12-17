"""A recent geometric residual is shared without erasing foot calibration."""
import copy
from types import SimpleNamespace
import unittest
import numpy as np
from visual_runtime.original_case_sequence import OriginalCaseStairSequence
from visual_runtime.terrain_geometry import DepthEdge
import test_future_visual_position_refinement as future_tests


class CalibratedCommonLandingTests(unittest.TestCase):
    def fixture(self):
        task=OriginalCaseStairSequence(.005,[],None,.05,True,[.055,.05]);task.started=True
        task.gait=SimpleNamespace(frame=np.eye(3),origin=np.zeros(3),epoch=0.,engine=SimpleNamespace(
            events=[(0.,1.,1,np.array([.9,-.085,.296])),(1.6,2.6,0,np.array([1.205,.085,.146]))],
            clock_delay=0.,plan=lambda clock:(None,None)))
        task.decisions=[{'observed_tread':{'source_descending_transition':True,'front_case_x_m':.7,'back_case_x_m':1.},
            'landing_position_compensation':{'applied_forward_m':.05}},
            {'observed_tread':{'source_descending_transition':True,'front_case_x_m':1.,'back_case_x_m':1.3},
            'landing_position_compensation':{'applied_forward_m':.055}}]
        task.depth_edges=(DepthEdge(1.1,(1.,-.3,.3),(1.,.3,.3),.15,.008,160,1),)
        sample={'timestamp':1.1,'feet':np.array([[.51,.085,.45],[.81,-.085,.3]]),
            'up':np.ones(2),'loads':np.array([0.,180.]),'contacts':np.array([0,1],np.int32)}
        return task,sample

    def test_latest_valid_observation_updates_next_foot_and_keeps_calibrated_difference(self):
        task,sample=self.fixture();before=copy.deepcopy(task.gait.engine.events)
        update=task.observe_landing_geometry(sample,1.12)
        np.testing.assert_allclose(task.landing_offsets_by_side,[.095,.09],atol=1e-12)
        np.testing.assert_array_equal(task.offset_revisions_by_side,[1,1])
        self.assertAlmostEqual(update['common_translation_offset_m'],.04)
        self.assertAlmostEqual(np.diff(task.landing_offsets_by_side)[0],-.005)
        for actual,expected in zip(task.gait.engine.events,before):
            self.assertEqual(actual[:3],expected[:3]);np.testing.assert_array_equal(actual[3],expected[3])
        self.assertIsNone(task.observe_landing_geometry(sample,1.13))
        self.assertEqual(task.offset_revision,1)

    def test_next_landing_replaces_old_common_residual_instead_of_accumulating(self):
        task,sample=self.fixture();task.observe_landing_geometry(sample,1.12)
        task.depth_edges=(DepthEdge(2.7,(1.3,-.3,.15),(1.3,.3,.15),0.,.008,160,1),)
        sample.update(timestamp=2.7,feet=np.array([[1.12,.085,.15],[.81,-.085,.3]]),
            loads=np.array([180.,0.]),contacts=np.array([1,0],np.int32))
        # This recorded left goal used .055; its +.030 geometric error
        # implies .085, regardless of the subsequently estimated .095.
        task.observe_landing_geometry(sample,2.72)
        np.testing.assert_allclose(task.landing_offsets_by_side,[.085,.08],atol=1e-12)
        self.assertAlmostEqual(task.landing_common_offset_m,.03)

    def test_missing_geometry_and_noise_do_not_change_either_foot(self):
        task,sample=self.fixture();sample['feet'][1,0]=.851
        self.assertFalse(task.observe_landing_geometry(sample,1.12)['offset_updated'])
        np.testing.assert_array_equal(task.offset_revisions_by_side,[0,0])
        task.depth_edges=();sample['timestamp']=1.18
        self.assertIsNone(task.observe_landing_geometry(sample,1.2))
        np.testing.assert_allclose(task.landing_offsets_by_side,[.055,.05])

    def test_common_revision_refreshes_opposite_next_foot_without_rewriting_active_event(self):
        task,model,state,terrain=future_tests.FutureVisualPositionTests().fixture()
        measured,sample=self.fixture();measured.observe_landing_geometry(sample,1.12)
        task.dynamic_landing_compensation=True;task.landing_offsets_by_side=measured.landing_offsets_by_side.copy()
        task.offset_revisions_by_side=measured.offset_revisions_by_side.copy()
        task.refined_events.add(2);task.refined_offset_revision[2]=0
        before=copy.deepcopy(task.gait.engine.events)
        self.assertTrue(task._refine_next_position(state,model,terrain,3.9))
        self.assertEqual([e[:3] for e in task.gait.engine.events],[e[:3] for e in before])
        task.gait.engine.clock=4.4;active=copy.deepcopy(task.gait.engine.events)
        task.offset_revisions_by_side+=1
        self.assertFalse(task._refine_next_position(state,model,terrain,4.4))
        for actual,expected in zip(task.gait.engine.events,active):np.testing.assert_array_equal(actual[3],expected[3])

    def test_invalid_calibration_rejected(self):
        for priors in [[.05], [.05,np.nan], [.16,.05]]:
            with self.assertRaises(ValueError):OriginalCaseStairSequence(.005,[],None,.05,True,priors)


if __name__=='__main__':unittest.main()
