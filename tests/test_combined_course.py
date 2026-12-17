"""Check physical route restrictions in the flattened simulator stage."""
import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics
from simulation.mission_assets import author


def test_combined_course(tmp_path):
    layouts=[]
    for seed in range(701,706):
        path,meta=author('task06',seed,tmp_path/str(seed))
        stage=Usd.Stage.Open(str(path))
        objects={o['name']:o for o in meta['objects']}

        def bounds(name):
            prim=stage.GetPrimAtPath('/Mission/'+name+'/Collision')
            vis=stage.GetPrimAtPath(str(prim.GetPath())+'_visual')
            assert UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get()
            assert not UsdPhysics.CollisionAPI(vis).GetCollisionEnabledAttr().Get()
            pts=np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get())
            np.testing.assert_array_equal(pts,UsdGeom.Mesh(vis).GetPointsAttr().Get())
            transform=UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            points=np.array([transform.Transform(tuple(map(float,p))) for p in pts])
            return points.min(0),points.max(0)

        pillars=[objects[f'Pillar{i}'] for i in range(3)]
        layouts.append(tuple(p['radius_m'] for p in pillars))
        for p in pillars:
            lo,hi=bounds(p['name'])
            assert p['shape']=='cylinder'
            np.testing.assert_allclose(hi[:2]-lo[:2],2*p['radius_m'],atol=1e-6)
            assert lo[1]>-1.3 and hi[1]<1.3
        for side in ['Left','Right']:
            a,b=bounds('BarrierColumns'+side)
            c,d=bounds('BarrierCourse'+side)
            assert a[0]<bounds('Pillar0')[0][0] and bounds('Pillar2')[1][0]<b[0]
            assert abs(b[0]-c[0])<1e-6
            assert abs(c[0]-bounds('stairs_up_0')[0][0])<1e-6
            assert abs(d[0]-bounds('terrain_patch_4')[1][0])<1e-6
            for lo,hi in [(a,b),(c,d)]:
                assert lo[2]<.002 and hi[2]>3.4
                assert abs(max(abs(lo[1]),abs(hi[1]))-5)<1e-6
            half=min(abs(c[1]),abs(d[1]))
            for name in objects:
                if name.startswith(('terrain_patch_','stairs_')):
                    lo,hi=bounds(name)
                    assert lo[1]<=-half+1e-6 and hi[1]>=half-1e-6
        assert objects['TargetObject']['dynamic']
        assert bounds('PlatformTable')[0][0]>d[0]
    assert len(set(layouts))==5
