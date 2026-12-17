import unittest
import numpy as np
from scripts.calibrate_touchdown_height import vertical_gap
from visual_runtime.original_case_sequence import OriginalCaseStairSequence,original_event_schedule
from visual_runtime.terrain_geometry import DepthEdge
import test_landing_position_calibration as geometry


class TouchdownHeightTests(unittest.TestCase):
    def test_edge_interpolation_rejects_missing_stale_and_conflicting_planes(self):
        e=DepthEdge(1.,(1.,-.2,.298),(1.,.2,.302),.15,.005,90,1)
        conflict=DepthEdge(1.,(1.,-.2,.32),(1.,.2,.32),.15,.005,90,1)
        def gap(edges,y=0.,ts=1.):return vertical_gap(edges,[.85,y,.325],[.9,y,.296],ts)
        self.assertAlmostEqual(gap([e]),.025)
        for invalid in [gap([]),gap([e],.4),gap([e],ts=1.1),gap([e,conflict])]:
            self.assertIsNone(invalid)

    def test_command_only_once_no_plane_or_lane_change(self):
        model,state,task,terrain=geometry.LandingPositionCalibrationTests().setup_geometry()
        def goal(desc):
            return task._observed_goal(np.array([.85,.085,.3]),0,state,model,terrain,1.1,{'source_descending_transition':desc})
        up=goal(False)[0];down=goal(True)[0]
        task.touchdown_height_bias_m=-.022
        np.testing.assert_allclose(goal(False)[0],up)
        for _ in range(2):
            pos,decision=goal(True)
            np.testing.assert_allclose(pos-down,[0,0,-.022],atol=1e-10)
            self.assertAlmostEqual(decision['observed_ground'][2],.3,places=6)
            self.assertEqual(decision['landing_position_compensation']['vertical_m'],-.022)
        cfg=task.gait.cfg
        def schedule(bias):
            goals=[np.array([.3*i,.085*(-1)**i,h+(bias if i>2 else 0)]) for i,h in enumerate([0.,.15,.3,.15,0.])]
            return [e[:3] for e in original_event_schedule(goals,cfg).events]
        self.assertEqual(schedule(0.),schedule(-.022))

    def test_invalid_bias_rejected(self):
        for value in [.01,-.04,np.nan]:
            with self.assertRaises(ValueError):OriginalCaseStairSequence(.005,[],None,touchdown_height_bias_m=value)
