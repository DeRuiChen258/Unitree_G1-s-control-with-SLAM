import unittest
import mujoco as mj
import numpy as np
from evaluation.support_contact import SoleSupportClassifier


class SupportContactTests(unittest.TestCase):
    def scene(self):
        m = mj.MjModel.from_xml_string('''<mujoco><worldbody>
          <geom name="stair" type="box" pos="0 0 .075" size=".2 .3 .075"/>
          <body pos=".2 0 .155"><freejoint/><geom name="sole" type="sphere" size=".005" mass=".1"/></body>
        </worldbody></mujoco>''')
        d = mj.MjData(m);mj.mj_fwdPosition(m, d)
        return SoleSupportClassifier(m), d

    def test_diagonal_upper_edge_support_is_distinct_from_hitting_the_riser(self):
        audit, d = self.scene()
        check = lambda point, normal: audit.classify(1, 0, np.array(point), normal, d.geom_xpos, d.geom_xmat, np.array([0., 0., 1.]))
        valid, info = check([.2, 0., .15], [-.8, 0., .6])
        self.assertTrue(valid);self.assertEqual(info["reason"], "sole_on_upper_edge")
        valid, info = check([.2, 0., .10], [-.8, 0., .6])
        self.assertFalse(valid);self.assertEqual(info["reason"], "riser_below_upper_face")
        self.assertFalse(check([.2, 0., .15], [-1., 0., 0.])[0])
        self.assertFalse(check([.2, 0., .16], [0., 0., -1.])[0])

    def test_box_side_cannot_be_reclassified_by_touching_the_upper_edge(self):
        m = mj.MjModel.from_xml_string('''<mujoco><worldbody>
          <geom type="box" pos="0 0 .075" size=".2 .3 .075"/>
          <body pos=".21 0 .15"><freejoint/><geom type="box" size=".01 .02 .01" mass=".1"/></body>
        </worldbody></mujoco>''')
        d = mj.MjData(m);mj.mj_fwdPosition(m, d)
        valid, info = SoleSupportClassifier(m).classify(1, 0, np.array([.2, 0., .15]), [-.8, 0., .6],
                                                        d.geom_xpos, d.geom_xmat, np.array([0., 0., 1.]))
        self.assertFalse(valid);self.assertFalse(info["lower_sole_feature"])
