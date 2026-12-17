"""First-descent calibration uses applied references and measured residuals."""
import unittest
from scripts.calibrate_initial_landing import first_landing_priors


class InitialLandingCalibrationTests(unittest.TestCase):
    def inputs(self):
        decisions={i:{'side':side,'landing_position_compensation':{'applied_forward_m':bias}}
            for i,side,bias in [(13,1,.05),(14,0,.04),(15,1,.09)]}
        rows=[{'source_event_index':i,'measurement':{'timestamp_s':ts,'centre_minus_foot_m':error,'edge_bracket_m':.008}}
            for i,ts,error in [(13,20.8,-.004),(13,20.88,-.006),(14,22.48,.045),(15,24.08,.015)]]
        return rows,decisions

    def test_first_landing_per_foot_uses_event_median_and_actual_applied_reference(self):
        rows,decisions=self.inputs();records=first_landing_priors(rows,decisions)
        self.assertEqual([r['side'] for r in records],[0,1])
        self.assertEqual([r['source_event_index'] for r in records],[14,13])
        self.assertAlmostEqual(records[0]['offset_m'],.085)
        self.assertAlmostEqual(records[1]['offset_m'],.045)
        self.assertEqual(len(records[1]['samples']),2)

    def test_later_landings_do_not_change_initial_transition_calibration(self):
        rows,decisions=self.inputs();expected=first_landing_priors(rows,decisions)
        rows[-1]['measurement']['centre_minus_foot_m']=.06
        self.assertEqual(first_landing_priors(list(reversed(rows)),decisions),
            [expected[0],{**expected[1],'samples':list(reversed(expected[1]['samples']))}])

    def test_missing_foot_rejected(self):
        rows,decisions=self.inputs()
        with self.assertRaises(ValueError):first_landing_priors([r for r in rows if r['source_event_index']!=14],decisions)

    def test_nonfinite_and_unbounded_calibration_rejected(self):
        for value in [float('nan'),.3]:
            rows,decisions=self.inputs();rows[2]['measurement']['centre_minus_foot_m']=value
            with self.assertRaises(ValueError):first_landing_priors(rows,decisions)


if __name__=='__main__':unittest.main()
