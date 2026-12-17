"""Actual task02 failed-map regression: exploration must fit the planner radius."""
import hashlib
import json
from pathlib import Path
import unittest
import numpy as np
import visual_navigation as nav


class FrontierBodyRadiusTests(unittest.TestCase):
    def test_recorded_pillar_frontier_is_reachable_with_same_body_radius(self):
        fixture=Path(__file__).parent/'fixtures/pillar_frontier_radius_v1.npz'
        meta=json.loads(fixture.with_suffix('.json').read_text())
        self.assertEqual(hashlib.sha256(fixture.read_bytes()).hexdigest(),meta['sha256'])
        with np.load(fixture,allow_pickle=False) as d:
            m=nav.NavigationMap(-6,-6,.04,650,450);a=d['cells'];now=float(d['now'])
            points=np.concatenate([a[:,[0,1,2]],a[:,[0,1,3]]])
            m.update(np.ascontiguousarray(points,np.float32),now);m.contact_support(d['feet'],d['contacts'],now)
            radius=float(d['radius']);goal=m.frontier(d['start'],now,d['forward'],radius=radius)
            self.assertGreater(np.linalg.norm(goal[:2]-d['start'][:2]),.4)
            self.assertTrue(m.plan(d['start'],goal,now,radius=radius).valid)
            for bad in [float('nan'),float('inf'),-1.,2.]:
                with self.assertRaises(ValueError):m.frontier(d['start'],now,d['forward'],radius=bad)


if __name__=='__main__':unittest.main()
