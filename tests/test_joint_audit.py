import unittest
import numpy as np
from evaluation.joints import JointLimitAudit


class JointAuditTests(unittest.TestCase):
    def make_audit(self):
        return JointLimitAudit(["ankle", "knee"], [[-.2, .2], [-.1, 2.]], [20., 30.], [25., 88.])

    def test_physical_limit_violations_are_independent_and_first_event_is_preserved(self):
        a = self.make_audit()
        a.sample(.005, [0., .3], [1., 0.], [2., 30.])
        self.assertTrue(a.summary()["pass_limits"])
        a.sample(.010, [.202, .3], [21., 0.], [2., 30.])
        a.sample(.015, [0., .3], [1., 0.], [2., 90.])
        s = a.summary()
        self.assertFalse(s["pass_limits"])
        self.assertEqual(s["violating_steps"], dict(position=1, velocity=1, torque=1))
        self.assertAlmostEqual(s["peak_excess"]["position_rad"], .002)
        self.assertEqual(s["first_violation"]["timestamp"], .010)
        self.assertEqual(s["first_violation"]["violations"][0]["joint"], "ankle")

    def test_empty_or_nonfinite_samples_cannot_pass(self):
        a = self.make_audit()
        self.assertFalse(a.summary()["pass_limits"])
        with self.assertRaises(ValueError): a.sample(.1, [np.nan, 0.], [0., 0.], [0., 0.])
        with self.assertRaises(ValueError): a.sample(.1, [0.], [0., 0.], [0., 0.])
        with self.assertRaises(ValueError): JointLimitAudit(["x"], [[1., -1.]], [20.], [25.])
