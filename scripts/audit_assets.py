"""Offline USD physics inventory; evaluator-only, never imported by online code."""
import argparse
import hashlib
import json
from pathlib import Path
from pxr import Usd, UsdGeom, UsdPhysics

ROOT = Path(__file__).resolve().parents[1]


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--asset", type=Path, default=ROOT.parent / "Action/Unitree_rl/assets/unitree_model/G1/29dof/usd/g1_29dof_rev_1_0/g1_29dof_rev_1_0.usd")
    p.add_argument("--output", type=Path, default=ROOT / "results/audit/g1_asset.json")
    a = p.parse_args()
    stage = Usd.Stage.Open(str(a.asset))
    if stage is None:
        raise RuntimeError("USD could not be opened")
    bodies = [];colliders = [];joints = [];masses = []
    # G1 colliders live in instanceable geometry references; default traversal
    # would omit them and incorrectly report that the asset had no colliders.
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            bodies.append({"path": str(prim.GetPath()), "kinematic": UsdPhysics.RigidBodyAPI(prim).GetKinematicEnabledAttr().Get()})
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            colliders.append({"path": str(prim.GetPath()), "enabled": UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get(),
                              "geometry": prim.GetTypeName()})
        if prim.HasAPI(UsdPhysics.MassAPI):
            api = UsdPhysics.MassAPI(prim)
            masses.append({"path": str(prim.GetPath()), "mass": api.GetMassAttr().Get(),
                           "inertia": str(api.GetDiagonalInertiaAttr().Get())})
        if prim.IsA(UsdPhysics.Joint):
            joints.append({"path": str(prim.GetPath()), "type": prim.GetTypeName(),
                           "lower": prim.GetAttribute("physics:lowerLimit").Get(),
                           "upper": prim.GetAttribute("physics:upperLimit").Get()})
    report = {"asset": str(a.asset.resolve()), "sha256": hashlib.sha256(a.asset.read_bytes()).hexdigest(),
              "meters_per_unit": UsdGeom.GetStageMetersPerUnit(stage), "up_axis": str(UsdGeom.GetStageUpAxis(stage)),
              "bodies": bodies, "colliders": colliders, "joints": joints, "mass": masses,
              "status": "PARTIAL", "scope": "Offline schema inventory only",
              "unverified": ["visual/collider geometric alignment", "runtime collision filters and all self-collision pairs",
                             "initial penetrations", "continuous collision and contact offset tolerances",
                             "physical grasp", "full-body constraints"]}
    a.output.parent.mkdir(parents=True, exist_ok=True)
    a.output.write_text(json.dumps(report, indent=2))
    print(f"rigid_bodies={len(bodies)} colliders={len(colliders)} joints={len(joints)} unit={report['meters_per_unit']}")
    if not bodies or not colliders:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
