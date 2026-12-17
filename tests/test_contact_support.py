import unittest
from types import SimpleNamespace
import numpy as np
from visual_runtime.contact_support import observed_support_mask


class ContactSupportTests(unittest.TestCase):
    def test_suspended_low_toe_does_not_replace_a_bearing_high_heel(self):
        class Stair:
            def surface(self,x,y,now):return SimpleNamespace(valid=True,roughness=0.,height=.451 if x<0 else .301)
        points=np.array([[-.1,0.,.451],[.1,0.,.381]])
        mask,info=observed_support_mask(points,Stair(),0.)
        self.assertEqual(mask,1);self.assertEqual(info['reason'],'observed_multilevel_support')

    def test_flat_support_and_unknown_map_preserve_geometric_fallback(self):
        points=np.array([[-.1,0.,.001],[.1,0.,.001]])
        class Flat:
            def surface(self,*args):return SimpleNamespace(valid=True,roughness=0.,height=0.)
        class Unknown:
            def surface(self,*args):return SimpleNamespace(valid=False,roughness=0.,height=0.)
        self.assertEqual(observed_support_mask(points,Flat(),0.)[0],0)
        self.assertEqual(observed_support_mask(points,Unknown(),0.)[0],0)
