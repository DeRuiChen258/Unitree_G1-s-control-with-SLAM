import unittest
from visual_runtime.original_case_sequence import OriginalCaseStairSequence
from scripts.calibrate_lane_transition import transfer_sample


class LaneTransferTests(unittest.TestCase):
    def test_crest_only_no_double_counting(self):
        t=OriginalCaseStairSequence(.005,[],None,dynamic_landing_compensation=True,lateral_terrain_alignment=True,
            same_foot_alignment=True,lane_transfer={'side':1,'offset_m':-.027})
        t.decisions=[{},dict(side=1,landing_position_compensation={'offset_context':'CREST_DESCENT'})]
        raw=dict(prior_event=1,bias_m=-.035,midline_delta_m=-.03,command_minus_sole_m=-.005)
        pred=t._transfer_bias(raw,1,.085)
        self.assertAlmostEqual(pred['bias_m'],-.062)
        self.assertEqual(t._transfer_bias(pred,1,.085),pred)
        self.assertEqual(t._transfer_bias(raw,0,.085),raw)
        self.assertEqual(t._transfer_bias(raw,1,.05),raw)
        t.decisions[1]['landing_position_compensation']['offset_context']='CONTINUED_DESCENT'
        self.assertEqual(t._transfer_bias(raw,1,.085),raw)

    def test_reject_invalid(self):
        for side,x in [(2,.01),(0,float('nan')),(1,-.09)]:
            with self.assertRaises(ValueError):
                OriginalCaseStairSequence(.005,[],None,dynamic_landing_compensation=True,lateral_terrain_alignment=True,
                    same_foot_alignment=True,lane_transfer={'side':side,'offset_m':x})

    def test_calibration_uses_only_same_side_transition_and_unique_frames(self):
        plans=[dict(accepted=True,own_cad_foot_reference=[],source_event_index=i,side=1,
            landing_position_compensation={'offset_context':context,'same_foot_prediction':dict(prior_event=i-2,prior_side=1)})
            for i,context in [(3,'CREST_DESCENT'),(5,'CONTINUED_DESCENT'),(7,'CONTINUED_DESCENT')]]
        for i,ts,error in [(5,1.,-.02),(5,1.,-.02),(5,1.1,-.03),(7,3.,-.07)]:
            plans.append(dict(component='visual_dynamic_landing_bias',source_event_index=i,side=1,
                lateral_measurement=dict(timestamp_s=ts,desired_minus_foot_m=error)))
        self.assertAlmostEqual(transfer_sample(plans)['residual_m'],-.025)
        plans[0]['landing_position_compensation']['offset_context']='CONTINUED_DESCENT'
        with self.assertRaises(ValueError):transfer_sample(plans)
