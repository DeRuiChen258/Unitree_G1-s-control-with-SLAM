"""Check actual authored collision surfaces and reachable arena bounds."""
from pathlib import Path
import tempfile
import unittest
import numpy as np
from pxr import Usd,UsdGeom,UsdPhysics
from simulation.mission_assets import author


class StairSceneTests(unittest.TestCase):
    def test_ten_real_risers_each_way_and_goal_inside_the_physical_arena(self):
        with tempfile.TemporaryDirectory() as temporary:
            for task in ['task03','task06']:
                for seed in [701,702,703,704,705]:
                    path,layout=author(task,seed,Path(temporary)/f'{task}_{seed}')
                    stage=Usd.Stage.Open(str(path))
                    def points(name):
                        prim=stage.GetPrimAtPath('/Mission/'+name)
                        self.assertTrue(prim.IsValid(),name)
                        transform=UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                        return np.array([transform.Transform(p) for p in UsdGeom.Mesh(prim).GetPointsAttr().Get()])
                    def bounds(name):
                        p=points(name);return float(p[:,0].min()),float(p[:,0].max()),float(p[:,2].max())
                    up=[bounds(f'stairs_up_{i}/Collision') for i in range(10)]
                    down=[bounds(f'stairs_down_{i}/Collision') for i in range(9)]
                    platform=bounds('PlatformTop/Collision');floor=bounds('Arena/Floor')
                    np.testing.assert_allclose(np.diff([floor[2]]+[x[2] for x in up]),.15,atol=2e-7)
                    np.testing.assert_allclose(np.diff([platform[2]]+[x[2] for x in down]+[floor[2]]),-.15,atol=2e-7)
                    self.assertAlmostEqual(platform[2]-floor[2],1.5,places=6)
                    surfaces=up+[platform]+down
                    np.testing.assert_allclose([x[1] for x in surfaces[:-1]],[x[0] for x in surfaces[1:]],atol=3e-7)
                    self.assertGreater(bounds('Arena/BackWall')[1]-layout['goal_marker_position'][0],1.9)
                    self.assertGreater(floor[1]-layout['goal_marker_position'][0],1.9)
                    self.assertEqual(len(layout['stairs']),20)
                    for i in range(10):
                        name=f'stairs_up_{i}/Collision'
                        collider=stage.GetPrimAtPath('/Mission/'+name)
                        self.assertTrue(UsdPhysics.CollisionAPI(collider).GetCollisionEnabledAttr().Get())
                        np.testing.assert_array_equal(points(name),points(name+'_visual'))
                        self.assertFalse(UsdPhysics.CollisionAPI(stage.GetPrimAtPath('/Mission/'+name+'_visual')).GetCollisionEnabledAttr().Get())
