import unittest
import numpy as np
from visual_runtime.gait_timing import MeasuredGaitClock


class GaitTimingTests(unittest.TestCase):
    def test_short_dropouts_do_not_restart_touchdown_or_period_estimates(self):
        clock=MeasuredGaitClock()
        for i in range(40):clock.update([1,1],i*.001)
        initial=clock.last_touchdown.copy()
        for i in range(40,200):clock.update([i%4!=0,1],i*.001)
        np.testing.assert_array_equal(clock.last_touchdown,initial)
        self.assertEqual(len(clock.period_samples),0);self.assertTrue(clock.stable.all())

    def test_real_swing_learns_remaining_time_without_creating_contact(self):
        clock=MeasuredGaitClock()
        for i in range(600):
            left=not (.1<=i*.001<.3)
            clock.update([left,1],i*.001)
        self.assertAlmostEqual(clock.swing_duration,.2)
        for i in range(600,651):clock.update([0,1],i*.001)
        self.assertFalse(clock.stable[0]);self.assertAlmostEqual(clock.landing_delay(0,.65),.15)
        self.assertAlmostEqual(clock.landing_delay(0,.9),.06)
        with self.assertRaises(ValueError):clock.update([0,1],.1)


if __name__=='__main__':unittest.main()
