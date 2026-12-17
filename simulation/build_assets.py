"""Offline scene asset authoring; never imported by controller/perception."""
from pathlib import Path
import argparse
import json
import numpy as np
from PIL import Image, ImageDraw
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

ROOT = Path(__file__).resolve().parents[1]


def make_texture(path):
    rng = np.random.default_rng(6947)
    image = Image.new("RGB", (2048, 2048), (155, 158, 151))
    draw = ImageDraw.Draw(image)
    # Non-repeating visible albedo, not an observation or pre-recorded image.
    for _ in range(1600):
        x, y = rng.integers(0, 2010, 2)
        w, h = rng.integers(8, 65, 2)
        c = int(rng.integers(40, 210))
        draw.rectangle((int(x), int(y), int(x+w), int(y+h)), fill=(c, c, c))
    image.save(path)


def textured_mesh(stage, name, points, texture):
    mesh = UsdGeom.Mesh.Define(stage, name)
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    mesh.CreateSubdivisionSchemeAttr("none")
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, "faceVarying")
    st.Set([(0, 0), (1, 0), (1, 1), (0, 1)])
    material = UsdShade.Material.Define(stage, name + "/Material")
    shader = UsdShade.Shader.Define(stage, name + "/Material/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.85)
    reader = UsdShade.Shader.Define(stage, name + "/Material/UV")
    reader.CreateIdAttr("UsdPrimvarReader_float2")
    reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    reader.CreateOutput("result", Sdf.ValueTypeNames.Float2)
    image = UsdShade.Shader.Define(stage, name + "/Material/Texture")
    image.CreateIdAttr("UsdUVTexture")
    image.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(str(texture.resolve()))
    image.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
    image.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
    image.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(image.ConnectableAPI(), "rgb")
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim()).CreateCollisionEnabledAttr(True)
    return mesh


def build():
    directory = ROOT / "assets/generated"
    directory.mkdir(parents=True, exist_ok=True)
    texture = directory / "arena_albedo.png"
    make_texture(texture)
    stage = Usd.Stage.CreateNew(str(directory / "textured_arena.usda"))
    root = UsdGeom.Xform.Define(stage, "/Arena")
    stage.SetDefaultPrim(root.GetPrim())
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, "Z")
    textured_mesh(stage, "/Arena/Floor", [(-4,-5,.001),(16,-5,.001),(16,5,.001),(-4,5,.001)], texture)
    textured_mesh(stage, "/Arena/BackWall", [(10,-5,0),(10,5,0),(10,5,3),(10,-5,3)], texture)
    textured_mesh(stage, "/Arena/LeftWall", [(-4,5,0),(-4,5,3),(10,5,3),(10,5,0)], texture)
    textured_mesh(stage, "/Arena/RightWall", [(-4,-5,0),(10,-5,0),(10,-5,3),(-4,-5,3)], texture)
    stage.GetRootLayer().Save()
    (directory / "provenance.json").write_text(json.dumps({
        "purpose": "Physical textured scene for egocentric sensing; not input to online algorithms",
        "units": "m", "colliders": ["Floor", "BackWall", "LeftWall", "RightWall"],
        "floor_top": .001, "texture": str(texture), "generator": str(Path(__file__).resolve())}, indent=2))
    print(directory / "textured_arena.usda")


if __name__ == "__main__":
    build()
