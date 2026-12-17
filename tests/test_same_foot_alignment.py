import json
import unittest
import numpy as np
from visual_runtime.landing_offset import same_foot_lane_bias
from visual_runtime.original_case_sequence import OriginalCaseStairSequence
import test_lateral_landing_bias as fixtures
import test_landing_position_calibration as geometry
from test_lateral_terrain import sides


class SameFootTests(unittest.TestCase):
    def test_only_adjacent_same_foot_and_bounded(self):
        for records in [{}, {(0,1):{1.:(.01,.01)}}, {(2,0):{1.:(.01,.01)}},
                        {(0,0):{1.:(np.nan,.01)}}, {(0,0):{1.:(.07,.04)}}]:
            self.assertIsNone(same_foot_lane_bias(records,2,0,0.,.085))

    def test_fixed_frame_translation_and_no_reapplication(self):
        for shift in (0.,.24):
            r=same_foot_lane_bias({(1,1):{1.:(shift-.016,-.003),1.08:(shift-.018,-.005)}},3,1,shift+.024,.085)
            self.assertAlmostEqual(r['bias_m'],-.045)
            json.dumps(r,allow_nan=False)

    def test_contact_measurement_tracks_real_command_only_once(self):
        task,sample=fixtures.LateralLandingBiasTests().fixture()
        task.same_foot_alignment=True
        task.observe_landing_geometry(sample,1.12)
        task.observe_landing_geometry(sample,1.13)
        r=same_foot_lane_bias(task.touchdown_lanes,2,0,.025,.085)
        self.assertEqual(r['samples'],1)
        self.assertAlmostEqual(r['command_minus_sole_m'],.135-.105)
        self.assertAlmostEqual(r['bias_m'],.035)

    def test_geometry_checked_before_prediction_and_crest_excluded(self):
        model,state,task,terrain=geometry.LandingPositionCalibrationTests().setup_geometry()
        task.lateral_terrain_alignment=task.same_foot_alignment=True
        task.touchdown_lanes={(0,0):{.9:(.005,.004)}}
        task.lateral_depth_edges=sides()
        band={'source_descending_transition':True,'prior_transition_descending':True,'event_index':2}
        def goal():return task._observed_goal(np.array([.85,.085,.3]),0,state,model,terrain,1.1,band)
        pos,d=goal()
        self.assertAlmostEqual(pos[1],.094)
        self.assertAlmostEqual(d['landing_position_compensation']['geometric_centre_odom_m'][1],.115)
        band['prior_transition_descending']=False
        self.assertAlmostEqual(goal()[0][1],.115)
        task.lateral_depth_edges=()
        self.assertIsNone(goal())

    def test_requires_measured_inputs(self):
        with self.assertRaises(ValueError):OriginalCaseStairSequence(.005,[],None,same_foot_alignment=True)
