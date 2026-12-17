"""Native visual gating: unknown cells, measured braking, continuous authority."""
import unittest
import numpy as np
import visual_behavior as b
import visual_navigation as n
from test_navigation import plane


class MotionSelectorTests(unittest.TestCase):
    def feedback(self):
        f=b.MotionFeedback();f.tracking=True;f.vision_age=.01;f.flat_clear=True
        f.terrain_clear=True;f.depth_ready=True;f.double_support=True;return f

    def test_brake_before_handoff_and_stale_depth_cannot_start_it(self):
        s=b.VisualMotionSelector();f=self.feedback();self.assertEqual(s.update(f).state,'FAST')
        f.flat_clear=False;f.speed=1.08;f.now=.02;r=s.update(f)
        self.assertEqual(r.state,'BRAKE_FAST');self.assertEqual(r.fast_weight,1);self.assertEqual(r.fast_target,0)
        for i in range(2,30):
            f.now=i*.02;self.assertEqual(s.update(f).fast_weight,1)
        f.speed=.2;f.depth_ready=False;f.now=.6;self.assertEqual(s.update(f).fast_weight,1)
        f.depth_ready=True;f.double_support=False;f.now=.62;self.assertEqual(s.update(f).fast_weight,1)
        f.double_support=True;f.now=.64;self.assertEqual(s.update(f).state,'BLEND_HIKING')
        previous=1.
        for i in range(1,25):
            f.now=.64+i*.02;r=s.update(f);self.assertLessEqual(abs(r.fast_weight-previous),.05+1e-9);previous=r.fast_weight
        self.assertEqual(r.state,'HIKING');self.assertEqual(r.fast_weight,0);self.assertGreater(r.hiking_target,0)
        f.tracking=False;f.now=1.2;r=s.update(f);self.assertEqual(r.hiking_target,0)

    def test_hysteresis_fast_reentry_tilt_latch_and_no_privileged_fields(self):
        s=b.VisualMotionSelector();f=self.feedback();f.flat_clear=False
        for i in range(25):f.now=i*.02;r=s.update(f)
        self.assertEqual(r.state,'HIKING')
        f.flat_clear=True
        for i in range(10):f.now=.5+i*.02;self.assertEqual(s.update(f).fast_weight,0)
        f.double_support=False;f.now=.9;self.assertEqual(s.update(f).state,'HIKING')
        f.double_support=True;f.now=.92;self.assertEqual(s.update(f).state,'BLEND_FAST')
        for i in range(24):f.now=.94+i*.02;r=s.update(f)
        self.assertEqual(r.state,'FAST');self.assertEqual(r.fast_weight,1)
        f.tilt=.71;f.now=1.5;self.assertTrue(s.update(f).safe_stop)
        f.tilt=0;f.now=1.6;self.assertTrue(s.update(f).safe_stop)
        with self.assertRaises(AttributeError):f.seed=0
        f.now=.2
        with self.assertRaises(ValueError):s.update(f)

    def test_full_body_corridor_catches_between_ray_obstacle_unknown_and_age(self):
        m=n.NavigationMap(-2,-2,.04,150,100);origin=np.zeros(3);forward=np.array([1.,0.])
        m.update(plane(),0)
        r=m.flat_corridor(origin,forward,.1,0.,.38);self.assertTrue(r.valid,r.reason);self.assertGreater(r.checked_cells,500)
        # A thin obstacle at y=.16 is missed by legacy centre/+-.32 Fast rays.
        m.update(plane(.78,.88,.12,.20,.7,spacing=.006),.15)
        self.assertFalse(m.flat_corridor(origin,forward,.2,0.,.38).valid)
        m.update(plane(),.3);self.assertTrue(m.flat_corridor(origin,forward,.4,0.,.38).valid)
        self.assertFalse(m.flat_corridor(origin,forward,.9,0.,.38).valid)
        empty=n.NavigationMap(-2,-2,.04,150,100)
        empty.contact_support(np.array([[.5,.1,0],[.5,-.1,0]]),np.ones(2,np.int32),0.)
        self.assertFalse(empty.flat_corridor(origin,forward,0.,0.,.38).valid)
        m=n.NavigationMap(-2,-2,.04,150,100);points=plane()
        points=points[~((points[:,0]>.76)&(points[:,0]<.88)&(points[:,1]>.12)&(points[:,1]<.24))]
        m.update(np.ascontiguousarray(points),0.)
        self.assertFalse(m.flat_corridor(origin,forward,0.,0.,.38).valid)


if __name__=='__main__':unittest.main()
