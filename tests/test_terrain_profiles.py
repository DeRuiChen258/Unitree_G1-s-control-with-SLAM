"""Check physical Task04 geometry in the flattened simulator asset."""
from pathlib import Path
import tempfile
import unittest
import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics
from simulation.mission_assets import author
from simulation.terrain_profiles import PROFILES


class TerrainProfiles(unittest.TestCase):
    def test_collision_and_rendered_geometry_for_each_profile(self):
        expected=dict(uneven=5,slope=2,rubble=25,random_steps=6,narrow=2,
                      low_obstacles=3,spaced_pillars=3)
        self.assertEqual(set(PROFILES),set(expected))
        with tempfile.TemporaryDirectory() as tmp:
            for profile in PROFILES:
                signatures=[]
                for seed in [601,602]:
                    path,layout=author('task04',seed,Path(tmp)/f'{profile}_{seed}',profile)
                    stage=Usd.Stage.Open(str(path))
                    objects=[o for o in layout['objects'] if o['name']!='VisualGoalMarker']
                    self.assertEqual(len(objects),expected[profile])
                    signatures.append(objects)
                    for obj in objects:
                        prim='/Mission/'+obj['name']
                        collision=UsdGeom.Mesh.Get(stage,prim+'/Collision')
                        visible=UsdGeom.Mesh.Get(stage,prim+'/Collision_visual')
                        self.assertTrue(UsdPhysics.CollisionAPI(collision.GetPrim()).GetCollisionEnabledAttr().Get())
                        self.assertFalse(UsdPhysics.CollisionAPI(visible.GetPrim()).GetCollisionEnabledAttr().Get())
                        points=np.array(collision.GetPointsAttr().Get())
                        np.testing.assert_allclose(points,visible.GetPointsAttr().Get())
                        self.assertAlmostEqual(float(points[:,2].min())+obj['center'][2],.001,places=6)
                        self.assertLess(obj['center'][0]+points[:,0].max(), layout['goal_marker_position'][0])
                        if profile=='slope':
                            heights=points[[4,5],2].astype(float)+obj['center'][2]
                            np.testing.assert_allclose(heights,obj['top_heights_m'],atol=1e-6)
                            top=UsdGeom.Mesh.Get(stage,prim+'/AlbedoTop')
                            np.testing.assert_allclose(np.array(top.GetPointsAttr().Get())[:,2],points[4:,2]+1e-5,atol=1e-6)
                    if profile=='slope':
                        self.assertGreater(objects[0]['rise_m'],0)
                        self.assertEqual(objects[0]['top_heights_m'][1],objects[1]['top_heights_m'][0])
                    if profile=='narrow':
                        self.assertGreater(abs(objects[0]['center'][1]-objects[1]['center'][1])-.12,1.)
                    if profile=='spaced_pillars':
                        self.assertTrue(all(o['shape']=='cylinder' for o in objects))
                self.assertNotEqual(*signatures)

    def test_subscene_not_applied_to_original_staircase(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError):
                author('task03',601,Path(tmp)/'stairs','slope')

