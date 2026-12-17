import tempfile
import unittest
from pathlib import Path
import mujoco as mj
import numpy as np
from evaluation.sweep import SweptCollisionAudit,install_box_geometry
from evaluation.support_contact import SoleSupportClassifier


class SweptAuditTests(unittest.TestCase):
    def test_intermediate_sole_riser_collision_is_not_an_allowed_upper_edge(self):
        for height,forbidden in [(.10,True),(.153,False)]:
            m=mj.MjModel.from_xml_string(f'''<mujoco><worldbody>
              <geom type="box" pos="0 0 .075" size=".001 .2 .075"/>
              <body pos="-.02 0 {height}"><freejoint/><geom type="sphere" size=".005" mass=".1"/></body>
            </worldbody></mujoco>''')
            classifier=SoleSupportClassifier(m)
            def permitted(data,c):
                a,b=map(int,c.geom);normal=np.asarray(c.frame[:3])*(-1. if a==1 else 1.)
                return classifier.classify(1,0,c.pos,normal,data.geom_xpos,data.geom_xmat,np.array([0.,0.,1.]))[0]
            with tempfile.TemporaryDirectory() as directory:
                audit=SweptCollisionAudit(m,["stairs","sole"],lambda *_:True,Path(directory)/"sweep.jsonl",
                    contact_geometry=permitted,contact_policy_version=3)
                q=m.qpos0.copy();audit.sample(q,0.);q[0]=.02;audit.sample(q,.005);r=audit.close()
                self.assertEqual(r['forbidden_intermediate_overlap_steps']>0,forbidden)
                self.assertEqual(r['contact_policy_version'],3)

    def model(self):
        return mj.MjModel.from_xml_string('''<mujoco><worldbody>
          <geom type="box" size=".001 .2 .2"/>
          <body><freejoint/><geom type="sphere" size=".005" mass=".1"/></body>
        </worldbody></mujoco>''')

    def test_planar_replacement_rebuilds_collision_bounds_at_the_actual_floor(self):
        m=mj.MjModel.from_xml_string("""<mujoco><asset><mesh name="floor" vertex="-4 -5 .001 16 -5 .001 16 5 .001 -4 5 .001 6 0 .05"/></asset>
          <worldbody><geom type="mesh" mesh="floor"/><body pos="7 -1 .003"><freejoint/><geom type="sphere" size=".005" mass=".1"/></body></worldbody></mujoco>""")
        install_box_geometry(m,0,[6.,0.,.001],[1.,0,0,0],[10.,5.,1e-6])
        d=mj.MjData(m);mj.mj_fwdPosition(m,d)
        self.assertGreater(d.ncon,0)
        self.assertAlmostEqual(min(c.dist for c in d.contact),-.003001,places=6)
        d.qpos[2]=.02;mj.mj_fwdPosition(m,d);self.assertEqual(d.ncon,0)

    def test_detects_thin_wall_crossing_missed_at_both_endpoints(self):
        m=self.model();q=m.qpos0.copy();q[0]=-.02
        with tempfile.TemporaryDirectory() as d:
            a=SweptCollisionAudit(m,["wall","robot"],lambda *_:False,Path(d)/"sweep.jsonl")
            a.sample(q,0.);q[0]=.02;a.sample(q,.005);r=a.close()
            self.assertEqual(r["forbidden_intermediate_overlap_steps"],1)
            self.assertGreater(r["maximum_intermediate_penetration_m"],.004)
            self.assertEqual(r["coverage_gap_steps"],0)

    def test_clear_motion_and_coverage_exhaustion_are_distinguished(self):
        m=self.model();q=m.qpos0.copy();q[0]=-.1
        with tempfile.TemporaryDirectory() as d:
            a=SweptCollisionAudit(m,["wall","robot"],lambda *_:False,Path(d)/"sweep.jsonl",max_subdivisions=8)
            a.sample(q,0.);q[0]=-.09;a.sample(q,.005);q[0]=.3;a.sample(q,.01);r=a.close()
            self.assertEqual(r["coverage_gap_steps"],1)
            self.assertGreater(r["intermediate_samples"],0)


if __name__=="__main__":unittest.main()
