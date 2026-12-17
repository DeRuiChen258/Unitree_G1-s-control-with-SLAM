"""Task02 uses real variable cylindrical collision geometry, never marker boxes."""
import json
from pathlib import Path
import tempfile
import unittest
import numpy as np
from pxr import Usd,UsdGeom,UsdPhysics
from simulation.mission_assets import author


class PillarSceneTests(unittest.TestCase):
    def test_seeded_cylinder_collision_and_visual_geometry_match(self):
        layouts=[]
        with tempfile.TemporaryDirectory() as folder:
            for seed in [702,703]:
                path,metadata=author('task02',seed,Path(folder)/str(seed))
                stage=Usd.Stage.Open(str(path));pillars=[o for o in metadata['objects'] if o['name'].startswith('Pillar')]
                self.assertEqual(len(pillars),3)
                for p in pillars:
                    self.assertEqual(p['shape'],'cylinder');self.assertTrue(.16<=p['radius_m']<=.25)
                    mesh=UsdGeom.Mesh.Get(stage,'/Mission/'+p['name']+'/Collision')
                    self.assertTrue(UsdPhysics.CollisionAPI(mesh.GetPrim()).GetCollisionEnabledAttr().Get())
                    points=np.array(mesh.GetPointsAttr().Get(),float)
                    np.testing.assert_allclose(np.linalg.norm(points[:,:2],axis=1),p['radius_m'],atol=2e-8)
                    self.assertGreater(len(np.unique(points[:,:2],axis=0)),32)
                    visual=UsdGeom.Mesh.Get(stage,'/Mission/'+p['name']+'/Collision_visual')
                    np.testing.assert_array_equal(np.array(visual.GetPointsAttr().Get()),points)
                    self.assertFalse(UsdPhysics.CollisionAPI(visual.GetPrim()).GetCollisionEnabledAttr().Get())
                    self.assertLess(p['maximum_radial_mesh_error_m'],.0004)
                self.assertLess(abs(pillars[0]['center'][1]),pillars[0]['radius_m'])
                layouts.append(pillars)
        self.assertNotEqual(json.dumps(layouts[0],sort_keys=True),json.dumps(layouts[1],sort_keys=True))


if __name__=='__main__':unittest.main()
