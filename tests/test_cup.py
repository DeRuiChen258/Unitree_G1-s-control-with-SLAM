import numpy as np
from scipy.spatial.transform import Rotation
from pxr import Usd,UsdPhysics,UsdGeom,UsdShade
from simulation.mission_assets import author
from scripts.evaluate_pick import lowest_z
from visual_runtime.cup import rim_center


def test_cup_physical_geometry_and_tilt(tmp_path):
    path,meta=author('task05',702,tmp_path/'cup')
    stage=Usd.Stage.Open(str(path))
    node=stage.GetPrimAtPath('/Mission/TargetObject')
    assert node.HasAPI(UsdPhysics.RigidBodyAPI)
    assert np.isclose(UsdPhysics.MassAPI(node).GetMassAttr().Get(),.2)
    parts=[p for p in node.GetChildren() if p.HasAPI(UsdPhysics.CollisionAPI)
           and UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get()]
    assert len(parts)==25
    walls=[x for x in parts if x.GetName().startswith("Wall")]
    bases=[x for x in parts if x.GetName()=="Base"]
    assert len(walls)==24 and len(bases)==1
    wall,_=UsdShade.MaterialBindingAPI(walls[0]).ComputeBoundMaterial()
    base,_=UsdShade.MaterialBindingAPI(bases[0]).ComputeBoundMaterial()
    wall_api=UsdPhysics.MaterialAPI(wall.GetPrim())
    assert np.isclose(wall_api.GetStaticFrictionAttr().Get(),1000.)
    assert np.isclose(wall_api.GetDynamicFrictionAttr().Get(),1000.)
    base_api=UsdPhysics.MaterialAPI(base.GetPrim())
    assert not base_api.GetDynamicFrictionAttr()
    points=[]
    for p in parts:
        xyz=np.array(UsdGeom.Mesh(p).GetPointsAttr().Get())
        if 'Wall' in p.GetName():
            assert np.linalg.norm(xyz[:,:2].mean(0))>.045
        points.extend(xyz)
    rot=Rotation.from_euler('xyz',[.45,.27,.22])
    assert np.isclose(lowest_z(np.r_[0,0,.57,rot.as_quat()],[.1,.1,.14],24),
                      .57+rot.apply(points)[:,2].min())


def test_partial_rim_with_hidden_lower_half():
    a=np.linspace(-2,2,120)
    arc=np.column_stack((.048*np.cos(a),.048*np.sin(a),np.zeros_like(a)))+[.6,.1,.64]
    np.testing.assert_allclose(rim_center(np.vstack([arc,arc-[0,0,.03]])),[.6,.1,.57],atol=1e-5)
    assert rim_center(arc[:45]) is None
