from types import SimpleNamespace
import unittest
import numpy as np
from visual_runtime.descent_entry import FrameRelease,repeat_position,entrance_indices
from visual_runtime.original_case_sequence import OriginalCaseStairSequence,original_event_schedule
import test_landing_position_calibration as fixture


class EntranceTests(unittest.TestCase):
    def setUp(self):
        self.decisions=[{'observed_tread':dict(source_descending_transition=i>=3,
            observed_height_case_m=z,front_case_x_m=.3*i,back_case_x_m=.3*i+.3)}
            for i,z in enumerate([.0,.15,.45,.31,.165])]
        self.goals=[np.array([i*.3+.04,.1,d['observed_tread']['observed_height_case_m']-.004])
            for i,d in enumerate(self.decisions)]
        self.gait=SimpleNamespace(forward_stride=.3,cfg={'half_width_m':.085})

    def test_repeat_uses_locked_second_not_inter_command_spacing(self):
        self.assertEqual(entrance_indices(self.decisions),(3,4))
        self.goals[3][0]-=.05
        for i in range(5,12):
            p,meta=repeat_position(self.decisions,self.goals,i,i%2,self.gait)
            np.testing.assert_allclose(p,[1.24+.3*(i-4),.085*(-1)**i,.161-.145*(i-4)])
            self.assertFalse(meta['visual_correction'])
        self.assertIsNone(repeat_position(self.decisions,self.goals,4,0,self.gait))

    def test_irregular_or_missing_entrance_rejected(self):
        self.decisions[4]['observed_tread']['back_case_x_m']+=.1
        with self.assertRaises(ValueError):repeat_position(self.decisions,self.goals,5,1,self.gait)
        self.assertIsNone(entrance_indices(self.decisions[:3]))

    def test_no_bias_or_refinement_after_pair(self):
        model,state,t,terrain=fixture.LandingPositionCalibrationTests().setup_geometry()
        t.entry_only=True;t.lateral_terrain_alignment=True
        evidence={'source_descending_transition':True,'source_repeat':{'reference_case_m':[.92,-.085,.295]}}
        p,d=t._observed_goal(np.array([.85,-.085,.3]),1,state,model,terrain,1.1,evidence)
        np.testing.assert_allclose(p,[.92,-.085,.295])
        self.assertEqual(d['landing_position_compensation']['applied_forward_m'],0)
        self.assertIsNone(t._observed_goal(np.array([.99,-.085,.3]),1,state,model,terrain,1.1,evidence))
        self.assertIsNone(t.observe_landing_geometry({},2.))
        t.started=True;t.decisions=self.decisions+[d]
        t.gait.engine.events=original_event_schedule(self.goals+[p],t.gait.cfg).events
        now=t.gait.engine.events[-1][0]-.1
        self.assertFalse(t._refine_next_position(state,model,terrain,now))

    def test_frame_age_is_causal_and_nonblocking(self):
        r=FrameRelease()
        self.assertIsNone(r.poll({'timestamp':.08},.12))
        self.assertIsNone(r.poll({'timestamp':.16},.18))
        self.assertEqual(r.poll(None,.185)['timestamp'],.08)
        self.assertIsNone(r.poll(None,.76))
        with self.assertRaises(ValueError):r.poll({'timestamp':.9},.8)

    def test_incompatible_previous_modes_rejected(self):
        with self.assertRaises(ValueError):OriginalCaseStairSequence(.005,[],None,entry_only=True,same_foot_alignment=True)

    def test_second_trim_is_causal_nonaccumulating_and_preserves_source_schedule(self):
        model,state,t,terrain=fixture.LandingPositionCalibrationTests().setup_geometry()
        t.entry_only=True;t.second_trim_m=np.array([-.012,.004])
        t._publish(list(zip(self.goals,self.decisions)),0.,state)
        t.refined_events.add(4)
        a,b=t.gait.engine.events[3:5]
        clock=a[1]+.2
        d=t.decisions[4];d['observed_tread']['observed_lateral_reference']={'timestamp_s':clock-.25}
        d['landing_position_compensation']=dict(applied_forward_m=.10,lateral_reference_bias_m=.01)
        before=b[3].copy()
        for ts in [a[1]+.14,b[0]]:
            self.assertFalse(t._finish_second_measurement((3,4),ts,ts))
        self.assertFalse(t._finish_second_measurement((3,4),clock,clock+.4))
        self.assertTrue(t._finish_second_measurement((3,4),clock,clock))
        self.assertFalse(t._finish_second_measurement((3,4),clock,clock))
        self.assertEqual(t.gait.engine.events[4][:3],b[:3])
        np.testing.assert_allclose(t.gait.engine.events[4][3]-before,[-.012,.004,0.])
        self.assertEqual(t.position_updates[-1]['entry_trim_m'],[-.012,.004])

    def test_unbounded_second_bias_rejected(self):
        for trim in ([.06,0.],[0.,np.nan],[.01]):
            with self.assertRaises(ValueError):OriginalCaseStairSequence(.005,[],None,entry_only=True,second_trim_m=trim)


    def test_late_descent_refinement_preserves_prefix_and_applies_once(self):
        model,state,t,terrain=fixture.LandingPositionCalibrationTests().setup_geometry()
        goals=self.goals+[np.array([1.6,-.085,.02])]
        decisions=self.decisions+[{'observed_tread':{'source_descending_transition':True},
            'landing_position_compensation':{'support_validated':True}}]
        t._publish(list(zip(goals,decisions)),0.,state)
        t.descent_refinements={3:[.04,-.01]};t.descent_refinement_release_s={3:.35}
        original=[(a,b,c,d.copy()) for a,b,c,d in t.gait.engine.events]
        prev_end=original[4][1];start=original[5][0]
        for clock in (prev_end+.15,prev_end+.35,start,start+.1):
            self.assertFalse(t._refine_descent_position((3,4),5,clock,clock,state,model,terrain))
        self.assertTrue(t._refine_descent_position((3,4),5,prev_end+.4,prev_end+.4,state,model,terrain))
        self.assertFalse(t._refine_descent_position((3,4),5,prev_end+.41,prev_end+.41,state,model,terrain))
        for old,new in zip(original[:5],t.gait.engine.events[:5]):
            self.assertEqual(old[:3],new[:3]);np.testing.assert_array_equal(old[3],new[3])
        self.assertEqual(original[5][:3],t.gait.engine.events[5][:3])
        np.testing.assert_allclose(t.gait.engine.events[5][3]-original[5][3],[.04,-.01,0])

    def test_return_plane_requires_adjoining_observed_step_and_extent(self):
        from dataclasses import replace
        from visual_runtime.terrain_geometry import TerrainBand
        from visual_runtime.descent_entry import observed_return_plane
        top=TerrainBand(1.,.085,6.64,6.94,.183,.01,.01,True)
        floor=TerrainBand(1.,.085,6.94,8.3,.033,.01,0.,False)
        self.assertIs(observed_return_plane([top,floor],.3,.15),floor)
        self.assertIsNone(observed_return_plane([floor],.3,.15))
        for bad in (replace(floor,back_is_boundary=True),replace(floor,back_x_m=7.1),
                    replace(floor,height_m=.13),replace(floor,front_x_m=7.1)):
            self.assertIsNone(observed_return_plane([top,bad],.3,.15))


    def test_fresh_geometry_keeps_original_event_identity(self):
        from unittest.mock import Mock
        from visual_runtime.terrain_geometry import TerrainBand
        model,state,t,terrain=fixture.LandingPositionCalibrationTests().setup_geometry()
        goals=self.goals+[np.array([1.6,-.085,.02])]
        decisions=self.decisions+[{'observed_tread':{'source_descending_transition':True,
            'centre_case_x_m':1.6,'observed_height_case_m':.024},
            'landing_position_compensation':{'support_validated':True}}]
        t._publish(list(zip(goals,decisions)),0.,state)
        t.fresh_descent_geometry=True
        t._bands=Mock(return_value=[TerrainBand(1.,-.085,1.45,1.75,.024,.01,.01)])
        t._observed_goal=Mock(return_value=(np.array([1.62,-.09,.02]),{
            'observed_tread':{'source_descending_transition':True},
            'landing_position_compensation':{'support_validated':True,'applied_forward_m':.1,
                'lateral_reference_bias_m':-.01}}))
        original=t.gait.engine.events[5]
        clock=t.gait.engine.events[4][1]+.2
        self.assertTrue(t._refine_descent_position((3,4),5,clock,clock,state,model,terrain))
        self.assertEqual(t.decisions[5]['source_event_index'],5)
        self.assertEqual(t.decisions[5]['source_event_start_s'],original[0])
        np.testing.assert_allclose(t.gait.engine.events[5][3],[1.62,-.09,.02])
        self.assertEqual(t.decisions[5]['landing_position_compensation']['applied_forward_m'],.1)
