"""Terrain-conditioned numeric bias cannot alter source decisions or clocks."""
import copy
import unittest
import numpy as np
from scripts.calibrate_initial_landing import terrain_transition_priors
from visual_runtime.original_case_sequence import OriginalCaseStairSequence
from visual_runtime.terrain_geometry import DepthEdge
import test_calibrated_common_landing as fixtures


class TerrainContextLandingTests(unittest.TestCase):
    def fixture(self):
        task,sample=fixtures.CalibratedCommonLandingTests().fixture()
        task.landing_context_offsets_m={'CREST_DESCENT':.05,'CONTINUED_DESCENT':.10}
        task.landing_context_revisions={k:0 for k in task.landing_context_offsets_m}
        task.decisions[1]['observed_tread']['prior_transition_descending']=True
        return task,sample

    def test_crest_residual_does_not_erase_continued_descent_bias(self):
        task,sample=self.fixture();before=copy.deepcopy(task.gait.engine.events)
        update=task.observe_landing_geometry(sample,1.12)
        self.assertEqual(update['offset_context'],'CREST_DESCENT')
        self.assertAlmostEqual(task.landing_context_offsets_m['CREST_DESCENT'],.09)
        self.assertEqual(task.landing_context_offsets_m['CONTINUED_DESCENT'],.1)
        self.assertEqual(task._landing_bias(0,task.decisions[1]['observed_tread']),('CONTINUED_DESCENT',.1,0))
        for actual,expected in zip(task.gait.engine.events,before):
            self.assertEqual(actual[:3],expected[:3]);np.testing.assert_array_equal(actual[3],expected[3])

    def test_context_is_from_measured_height_relation_and_keeps_original_lanes(self):
        task,sample=self.fixture()
        for side in [0,1]:
            self.assertEqual(task._landing_bias(side,{'source_descending_transition':True})[1],.05)
            self.assertEqual(task._landing_bias(side,{'source_descending_transition':True,'prior_transition_descending':True})[1],.1)
            self.assertIsNone(task._landing_bias(side,{'source_descending_transition':False})[0])

    def test_calibration_uses_equal_weight_per_event_and_both_continued_feet(self):
        decisions={i:{'side':side,'observed_tread':{'source_descending_transition':i>=13},
            'landing_position_compensation':{'applied_forward_m':bias}} for i,side,bias in
            [(12,0,0.),(13,1,.05),(14,0,.04),(15,1,.09)]}
        rows=[{'source_event_index':i,'measurement':{'timestamp_s':ts,'centre_minus_foot_m':error}}
            for i,ts,error in [(13,20.8,-.004),(13,20.88,-.006),(14,22.48,.045),(15,24.08,.015)]]
        offsets,records=terrain_transition_priors(rows,decisions)
        self.assertAlmostEqual(offsets['CREST_DESCENT'],.045)
        self.assertAlmostEqual(offsets['CONTINUED_DESCENT'],.095)
        self.assertEqual(len(records),3)
        with self.assertRaises(ValueError):terrain_transition_priors(rows[:-1],decisions)

    def test_invalid_context_and_range_rejected(self):
        for contexts in [{'bad':.05},{'CREST_DESCENT':np.nan,'CONTINUED_DESCENT':.1}]:
            with self.assertRaises(ValueError):OriginalCaseStairSequence(.005,[],None,landing_context_offsets_m=contexts)

    def test_shared_continued_bias_requires_adjacent_measurements_from_both_feet(self):
        task,sample=self.fixture()
        task.decisions[0]['observed_tread']['prior_transition_descending']=True
        update=task.observe_landing_geometry(sample,1.12)
        self.assertFalse(update['bilateral_context_ready']);self.assertFalse(update['offset_updated'])
        self.assertEqual(task.landing_context_offsets_m['CONTINUED_DESCENT'],.10)
        self.assertAlmostEqual(update['measured_required_forward_offset_m'],.09)
        task.depth_edges=(DepthEdge(2.7,(1.3,-.3,.15),(1.3,.3,.15),0.,.008,160,1),)
        sample.update(timestamp=2.7,feet=np.array([[1.08,.085,.15],[.81,-.085,.3]]),
            loads=np.array([180.,0.]),contacts=np.array([1,0],np.int32))
        task.decisions[1]['landing_position_compensation']['applied_forward_m']=.10
        update=task.observe_landing_geometry(sample,2.72)
        self.assertTrue(update['bilateral_context_ready'])
        self.assertAlmostEqual(task.landing_context_offsets_m['CONTINUED_DESCENT'],.13)
        # Mean/median of .09 and .17, bounded after combining to .13.
        self.assertTrue(update['offset_updated'])

    def test_measurements_separated_by_missing_landing_cannot_update_shared_bias(self):
        task,sample=self.fixture();task.decisions[0]['observed_tread']['prior_transition_descending']=True
        task.landing_context_measurements['CONTINUED_DESCENT']={0:(3,.12)}
        update=task.observe_landing_geometry(sample,1.12)
        self.assertFalse(update['bilateral_context_ready'])
        self.assertEqual(task.landing_context_offsets_m['CONTINUED_DESCENT'],.10)


if __name__=='__main__':unittest.main()
