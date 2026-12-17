"""Position calibration must preserve measured terrain and source timing."""
import copy
import unittest
import numpy as np
import visual_control as native
import visual_navigation as nav
from visual_runtime.original_case_sequence import OriginalCaseStairSequence,original_event_schedule
from visual_runtime.wbc_source_reference import SourceStairGait,source_posture,ROOT


class LandingPositionCalibrationTests(unittest.TestCase):
    def setup_geometry(self):
        model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'))
        model.update(np.array([0.,0.,.77]),np.array([1.,0,0,0]),np.zeros(3),np.zeros(3),source_posture(model.names),np.zeros(29))
        state=model.state();task=OriginalCaseStairSequence(.005,model.names,None,.0525937430222323)
        task.gait=SourceStairGait(state,0.,model.names)
        terrain=nav.NavigationMap(-1.,-1.,.01,300,200)
        x,y=np.meshgrid(np.arange(.7,1.,.002),np.arange(-.4,.4,.002))
        terrain.update(np.ascontiguousarray(np.column_stack([x.ravel(),y.ravel(),np.full(x.size,.3)]),np.float32),1.)
        return model,state,task,terrain

    def test_command_bias_preserves_original_footprint_check_at_measured_landing_centre(self):
        model,state,task,terrain=self.setup_geometry()
        centre=np.array([.87,.085,.3]);evidence={'centre_case_x_m':.87,'front_case_x_m':.74,'back_case_x_m':1.,
            'source_descending_transition':True}
        original=copy.deepcopy(evidence)
        goal,decision=task._observed_goal(centre,0,state,model,terrain,1.1,evidence)
        correction=decision['landing_position_compensation'];applied=correction['applied_forward_m']
        self.assertAlmostEqual(applied,correction['requested_forward_m'],places=12)
        self.assertAlmostEqual(goal[0],.87+applied,places=10);self.assertAlmostEqual(goal[1],.085,places=10)
        self.assertEqual(evidence,original);np.testing.assert_array_equal(centre,[.87,.085,.3])
        self.assertTrue(correction['support_validated'])
        self.assertEqual(correction['support_validated_at'],'OBSERVED_PHYSICAL_LANDING_CENTRE')
        self.assertIsNone(task._observed_goal(np.array([.99,.085,.3]),0,state,model,terrain,1.1,evidence))
        task.landing_forward_offset_m=0.
        baseline,_=task._observed_goal(centre,0,state,model,terrain,1.1,evidence)
        self.assertAlmostEqual(goal[2],baseline[2],places=10)

    def test_up_and_preparation_have_no_offset_and_event_clock_is_unchanged(self):
        model,state,task,terrain=self.setup_geometry()
        position=np.array([.85,-.085,.3])
        original,_=task._observed_goal(position,1,state,model,terrain,1.1,{'source_descending_transition':False})
        corrected,_=task._observed_goal(position,1,state,model,terrain,1.1,{'source_descending_transition':True})
        self.assertAlmostEqual(original[0],.85,places=10)
        goals=[np.array([.28,.085,-.004]),np.array([.50,-.085,-.004]),np.array([.85,.085,.446]),original]
        before=original_event_schedule(goals,task.gait.cfg)
        goals[-1]=corrected;after=original_event_schedule(goals,task.gait.cfg)
        np.testing.assert_array_equal([e[:3] for e in before.events],[e[:3] for e in after.events])
        self.assertEqual(before.descent_start_time,after.descent_start_time)
        self.assertEqual(before.end_time,after.end_time)

    def test_command_offset_cannot_hide_the_next_observed_tread_in_geometry_order(self):
        model,state,task,_=self.setup_geometry();task.landing_forward_offset_m=.14
        terrain=nav.NavigationMap(-1.,-1.,.02,200,100)
        x,y=np.meshgrid(np.arange(0.,1.8,.003),np.arange(-.4,.4,.003))
        z=np.select([x<.7,x<1.,x<1.3],[.45,.3,.15],0.)
        terrain.update(np.ascontiguousarray(np.column_stack([x.ravel(),y.ravel(),z.ravel()]),np.float32),1.)
        goals=[np.array([.55,.085,.446]),np.array([.99,-.085,.296])]
        task.decisions=[{'observed_tread':{'front_case_x_m':.7,'back_case_x_m':1.,'centre_case_x_m':.85,
            'observed_height_case_m':.3,'edge_bracket_width_m':[.02,.02]}}]
        upcoming=task._new_treads(state,model,terrain,1.1,goals)
        self.assertTrue(upcoming)
        evidence=upcoming[0][1]['observed_tread'];correction=upcoming[0][1]['landing_position_compensation']
        self.assertAlmostEqual(evidence['centre_case_x_m'],1.15,delta=.02)
        self.assertAlmostEqual(upcoming[0][0][0]-evidence['centre_case_x_m'],.14,places=10)
        self.assertEqual(correction['support_validated_at'],'OBSERVED_PHYSICAL_LANDING_CENTRE')

    def test_position_calibration_keeps_the_original_preview_function_and_clock(self):
        model,state,task,terrain=self.setup_geometry()
        baseline=OriginalCaseStairSequence(.005,model.names,None)
        baseline.gait=SourceStairGait(state,0.,model.names)
        geometric=[np.array([.28,.085,-.004]),np.array([.5,-.085,-.004]),
            np.array([.85,.085,.446]),np.array([1.15,-.085,.296])]
        baseline._publish([(g.copy(),{}) for g in geometric],0.,state)
        command=[g.copy() for g in geometric];command[-1][0]+=.0525937430222323
        decisions=[{}, {}, {}, {'landing_position_compensation':{'applied_forward_m':.0525937430222323}}]
        task._publish(list(zip(command,decisions)),0.,state)
        oracle=task.gait.cls.__new__(task.gait.cls);oracle.__dict__=copy.deepcopy(task.gait.engine.__dict__)
        oracle.preview=None;oracle.build_preview(task.preview_initial_state)
        for actual,expected in zip(task.gait.engine.preview,oracle.preview):
            np.testing.assert_allclose(actual,expected,atol=1e-12)
        self.assertAlmostEqual(task.gait.engine.events[-1][3][0],1.15+.0525937430222323,places=12)
        self.assertEqual([e[:3] for e in task.gait.engine.events],[e[:3] for e in baseline.gait.engine.events])


if __name__=='__main__':unittest.main()
