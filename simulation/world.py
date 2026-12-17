"""Simulation-side scene construction. No evaluator state is sent to the actor."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def add_observable_arena(scene_cfg,obstacles=True):
    import isaaclab.sim as sim
    from isaaclab.assets import AssetBaseCfg
    # The textured floor has its own real collider. Keep a single physical
    # ground surface rather than duplicating the inherited flat plane.
    scene_cfg.terrain=None
    scene_cfg.visual_arena = AssetBaseCfg(
        prim_path="/World/VisualArena",
        spawn=sim.UsdFileCfg(usd_path=str(ROOT / "assets/generated/textured_arena.usda")))
    # Physical textured box provides nearby non-planar ORB structure.
    for i, (position, size, color) in enumerate([
        ((2.4, -.9, .65), (.45, .45, 1.3), (.35, .45, .6)),
        ((3.2, .8, .5), (.5, .5, 1.), (.6, .5, .25)),
        ((5., -.1, .4), (.6, .6, .8), (.4, .6, .3)),
    ] if obstacles else []):
        setattr(scene_cfg, f"observability_box_{i}", AssetBaseCfg(
            prim_path=f"/World/ObservabilityBox{i}",
            spawn=sim.CuboidCfg(size=size, collision_props=sim.CollisionPropertiesCfg(collision_enabled=True),
                               visual_material=sim.PreviewSurfaceCfg(diffuse_color=color)),
            init_state=AssetBaseCfg.InitialStateCfg(pos=position)))
