from collections import deque
import unittest
import numpy as np
from visual_runtime.hiking_policy import select_depth_history


class HikingDepthHistoryTests(unittest.TestCase):
    def test_matches_pinned_cpp_deployment_buffer_sampling_at_50hz(self):
        history=deque([np.full((18,32),i,np.float32) for i in range(30)],maxlen=30)
        result=select_depth_history(history,[-22,-19,-16,-13,-10,-7,-4,-1])
        np.testing.assert_array_equal(result[:,0,0],[8,11,14,17,20,23,26,29])
        self.assertAlmostEqual((29-result[0,0,0])*.02,.42)
        np.testing.assert_allclose(np.diff(result[:,0,0])*.02,.06)

    def test_insufficient_history_and_nonfinite_input_are_rejected(self):
        with self.assertRaises(ValueError):select_depth_history([np.zeros((18,32),np.float32)],[-22,-19,-16,-13,-10,-7,-4,-1])
        with self.assertRaises(ValueError):select_depth_history([np.full((18,32),np.nan,np.float32)]*30,[-22,-19,-16,-13,-10,-7,-4,-1])
