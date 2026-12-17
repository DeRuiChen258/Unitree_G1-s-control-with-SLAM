"""Original preview receives observed support, original step keeps command bias."""
import copy
from unittest.mock import Mock
import unittest
import numpy as np
from visual_runtime.original_case_sequence import OriginalCaseStairSequence
from visual_runtime.wbc_source_reference import SourceStairGait
import test_landing_position_calibration as landing_tests


class GeometricSupportPreviewTests(unittest.TestCase):
    def fixture(self):
        model,state,task,terrain=landing_tests.LandingPositionCalibrationTests().setup_geometry()
        task.geometric_support_preview=True
        geometric=[np.array([.28,.085,-.004]),np.array([.5,-.085,-.004]),np.array([.85,.085,.446]),np.array([1.15,-.085,.296])]
        commands=[g.copy() for g in geometric];commands[-1]+=[.1,-.02,0.]
        decisions=[{}, {}, {}, {'landing_position_compensation':{'applied_forward_m':.1,'lateral_reference_bias_m':-.02}}]
        task._publish(list(zip(commands,decisions)),0.,state)
        return model,state,task,geometric,commands

    def test_original_numeric_preview_equals_same_geometric_case_without_bias(self):
        model,state,task,geometric,commands=self.fixture()
        oracle=OriginalCaseStairSequence(.005,model.names,None);oracle.gait=SourceStairGait(state,0.,model.names)
        oracle._publish([(g.copy(),{}) for g in geometric],0.,state)
        for actual,expected in zip(task.gait.engine.preview,oracle.gait.engine.preview):np.testing.assert_allclose(actual,expected,atol=1e-12)
        for event,command in zip(task.gait.engine.events,commands):np.testing.assert_array_equal(event[3],command)
        self.assertAlmostEqual(task.gait.engine.base_goal_y[-1],-.105)

    def test_preview_refresh_never_accumulates_bias_or_changes_source_clock_and_initial_state(self):
        model,state,task,geometric,commands=self.fixture();engine=task.gait.engine
        before=copy.deepcopy(engine.events);initial=copy.deepcopy(task.preview_initial_state);events=engine.events
        engine.clock=4.4;epoch=task.gait.epoch;cfg=copy.deepcopy(task.gait.cfg)
        task._build_preview();task._build_preview()
        self.assertIs(engine.events,events);self.assertEqual(engine.clock,4.4);self.assertEqual(task.gait.epoch,epoch);self.assertEqual(task.gait.cfg,cfg)
        np.testing.assert_array_equal(task.preview_initial_state.com,initial.com)
        for actual,expected in zip(engine.events,before):
            self.assertEqual(actual[:3],expected[:3]);np.testing.assert_array_equal(actual[3],expected[3])

    def test_failed_original_preview_restores_exact_command_event_objects(self):
        model,state,task,geometric,commands=self.fixture();engine=task.gait.engine;events=engine.events
        before=copy.deepcopy(events);engine.build_preview=Mock(side_effect=RuntimeError('source preview failure'))
        with self.assertRaisesRegex(RuntimeError,'source preview failure'):task._build_preview()
        self.assertIs(engine.events,events)
        for actual,expected in zip(engine.events,before):np.testing.assert_array_equal(actual[3],expected[3])


if __name__=='__main__':unittest.main()
