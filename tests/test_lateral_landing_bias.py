"""Same-frame lateral residual updates only the owning foot's future bias."""
import copy
import json
from types import SimpleNamespace
import unittest
import numpy as np
from visual_runtime.landing_offset import observe_lateral_landing_residual
from visual_runtime.original_case_sequence import OriginalCaseStairSequence
from visual_runtime.terrain_geometry import DepthEdge
import test_lateral_terrain as lateral_tests
import test_landing_position_calibration as landing_tests


class LateralLandingBiasTests(unittest.TestCase):
    def test_residual_in_transformed_frame_keeps_original_signed_lane(self):
        angle=.3;R=np.array([[np.cos(angle),-np.sin(angle),0.],[np.sin(angle),np.cos(angle),0.],[0.,0.,1.]])
        origin=np.array([2.,-1.,.2]);edges=[]
        for e in lateral_tests.sides():edges.append(DepthEdge(1.,tuple(R@e.endpoint_a_m+origin),tuple(R@e.endpoint_b_m+origin),.2,.006,70,1))
        residual=observe_lateral_landing_residual(edges,R,origin,R@np.array([.85,.095,.3])+origin,1.,180.,.085,0,1.)
        self.assertAlmostEqual(residual.desired_minus_foot_m,.02)
        for up,load in [(.98,180.),(1.,10.)]:
            self.assertIsNone(observe_lateral_landing_residual(edges,R,origin,R@np.array([.85,.095,.3])+origin,up,load,.085,0,1.))

    def fixture(self):
        task=OriginalCaseStairSequence(.005,[],None,.05,True,lateral_terrain_alignment=True,lateral_reference_offsets_by_side_m=[.02,-.02])
        task.started=True;task.lateral_depth_edges=lateral_tests.sides(timestamp=1.1)
        task.depth_edges=(DepthEdge(1.1,(1.,-.3,.3),(1.,.3,.3),.15,.008,100,1),)
        events=[(0.,1.,0,np.array([.9,.135,.296]))]
        task.gait=SimpleNamespace(engine=SimpleNamespace(events=events,clock_delay=0.,plan=lambda clock:(None,None)),
            frame=np.eye(3),origin=np.zeros(3),epoch=0.,cfg={'half_width_m':.085})
        task.decisions=[{'observed_tread':{'source_descending_transition':True,'front_case_x_m':.7,'back_case_x_m':1.},
            'landing_position_compensation':{'applied_forward_m':.05,'lateral_reference_bias_m':.02}}]
        sample={'timestamp':1.1,'feet':np.array([[.81,.105,.3],[.51,-.085,.45]]),'up':np.ones(2),
            'loads':np.array([180.,0.]),'contacts':np.array([1,0],np.int32)}
        return task,sample

    def test_applied_bias_plus_measurement_updates_one_foot_without_clock_or_goal_mutation(self):
        task,sample=self.fixture();before=copy.deepcopy(task.gait.engine.events)
        update=task.observe_landing_geometry(sample,1.12)
        self.assertTrue(update['lateral_offset_updated'])
        json.dumps(update,allow_nan=False)
        np.testing.assert_allclose(task.landing_lateral_offsets_m,[.03,-.02])
        np.testing.assert_array_equal(task.lateral_offset_revisions,[1,0])
        self.assertIsNone(task.observe_landing_geometry(sample,1.13))
        np.testing.assert_allclose(task.landing_lateral_offsets_m,[.03,-.02])
        self.assertEqual(task.gait.epoch,0.)
        for old,new in zip(before,task.gait.engine.events):
            self.assertEqual(old[:3],new[:3]);np.testing.assert_array_equal(old[3],new[3])

    def test_unknown_sides_cannot_update_lateral_bias_and_original_halfwidth_bounds_update(self):
        task,sample=self.fixture();task.lateral_depth_edges=()
        self.assertFalse(task.observe_landing_geometry(sample,1.12)['lateral_offset_updated'])
        task.landing_residual_samples.clear();task.lateral_depth_edges=lateral_tests.sides(timestamp=1.1)
        sample['feet'][0,1]=.05;task.decisions[0]['landing_position_compensation']['lateral_reference_bias_m']=.08
        task.observe_landing_geometry(sample,1.12)
        self.assertAlmostEqual(task.landing_lateral_offsets_m[0],.085)

    def test_command_bias_is_separate_from_observed_centre_and_original_footprint(self):
        model,state,task,terrain=landing_tests.LandingPositionCalibrationTests().setup_geometry()
        task.lateral_terrain_alignment=True;task.lateral_depth_edges=lateral_tests.sides()
        task.landing_lateral_offsets_m[:]=[.02,-.02]
        goal,decision=task._observed_goal(np.array([.85,.085,.3]),0,state,model,terrain,1.1,{'source_descending_transition':True})
        self.assertAlmostEqual(goal[1],.135)
        self.assertAlmostEqual(decision['landing_position_compensation']['geometric_centre_odom_m'][1],.115)
        self.assertAlmostEqual(decision['landing_position_compensation']['lateral_reference_bias_m'],.02)
        task.lateral_depth_edges=lateral_tests.sides(centre=.6)
        self.assertIsNone(task._observed_goal(np.array([.85,.085,.3]),0,state,model,terrain,1.1,{'source_descending_transition':True}))

    def test_invalid_lateral_prior_rejected(self):
        for prior in [[np.nan,0.],[.2,0.],[.02]]:
            with self.assertRaises(ValueError):OriginalCaseStairSequence(.005,[],None,lateral_reference_offsets_by_side_m=prior)


if __name__=='__main__':unittest.main()
