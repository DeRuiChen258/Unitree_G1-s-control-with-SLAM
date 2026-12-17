"""Seeded physical mission authoring. Forbidden as an online actor dependency.

The JSON layout is evaluator evidence only. Controllers receive rendered RGB-D,
proprioception and a semantic instruction; no geometry or seeded layout values.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from pxr import Gf,Usd,UsdGeom,UsdPhysics,UsdShade,Sdf
from simulation.build_assets import ROOT,textured_mesh


from simulation.terrain_profiles import PROFILES, build as build_terrain


def author(task,seed,directory,terrain_profile='uneven'):
    if terrain_profile not in PROFILES or (task!='task04' and terrain_profile!='uneven'):
        raise ValueError('Terrain subscenes are specific to Task04')
    directory=Path(directory);directory.mkdir(parents=True,exist_ok=False)
    rng=np.random.default_rng(seed)
    path=directory/"mission.usda";stage=Usd.Stage.CreateNew(str(path))
    root=UsdGeom.Xform.Define(stage,"/Mission");stage.SetDefaultPrim(root.GetPrim())
    UsdGeom.SetStageMetersPerUnit(stage,1.);UsdGeom.SetStageUpAxis(stage,"Z")
    arena=UsdGeom.Xform.Define(stage,"/Mission/Arena")
    arena.GetPrim().GetReferences().AddReference(str(ROOT/"assets/generated/textured_arena.usda"))
    objects=[]

    def box(name,center,size,color=(.48,.52,.57),yaw=0.,dynamic=False,mass=.2,texture=False,top_delta=0.):
        node=UsdGeom.Xform.Define(stage,"/Mission/"+name)
        node.AddTranslateOp().Set(Gf.Vec3d(*map(float,center)))
        node.AddRotateZOp().Set(float(np.degrees(yaw)))
        # Explicit closed mesh is visible to NewtonWarpRenderer, which does
        # not render all USD analytic primitives in this installed backend.
        cube=UsdGeom.Mesh.Define(stage,str(node.GetPath())+"/Collision")
        x,y,z=np.asarray(size,dtype=float)/2
        low,high=z-top_delta/2,z+top_delta/2
        if min(low,high)<=-z:
            raise ValueError('Degenerate terrain cross-section')
        top_surface=[(-x,-y,low),(x,-y,high),(x,y,high),(-x,y,low)]
        cube.CreatePointsAttr([(-x,-y,-z),(x,-y,-z),(x,y,-z),(-x,y,-z),*top_surface])
        cube.CreateFaceVertexCountsAttr([4]*6)
        cube.CreateFaceVertexIndicesAttr([3,2,1,0,4,5,6,7,0,1,5,4,1,2,6,5,2,3,7,6,3,0,4,7])
        cube.CreateSubdivisionSchemeAttr("none")
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim()).CreateCollisionEnabledAttr(True)
        UsdPhysics.MeshCollisionAPI.Apply(cube.GetPrim()).CreateApproximationAttr("convexHull")
        material=UsdShade.Material.Define(stage,str(node.GetPath())+"/Material")
        shader=UsdShade.Shader.Define(stage,str(node.GetPath())+"/Material/Surface")
        shader.CreateIdAttr("UsdPreviewSurface");shader.CreateInput("diffuseColor",Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        shader.CreateInput("roughness",Sdf.ValueTypeNames.Float).Set(.7)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),"surface")
        UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(material)
        if dynamic:
            UsdPhysics.RigidBodyAPI.Apply(node.GetPrim()).CreateRigidBodyEnabledAttr(True)
            UsdPhysics.MassAPI.Apply(node.GetPrim()).CreateMassAttr(float(mass))
        if texture:
            x,y,z=np.asarray(size)/2
            top=textured_mesh(stage,str(node.GetPath())+"/AlbedoTop",
                [(a,b,c+.00001) for a,b,c in top_surface],ROOT/"assets/generated/arena_albedo.png")
            UsdPhysics.CollisionAPI(top.GetPrim()).GetCollisionEnabledAttr().Set(False)
        objects.append({"name":name,"center":list(map(float,center)),"size":list(map(float,size)),
                        "yaw":float(yaw),"dynamic":dynamic,"mass_kg":mass if dynamic else None})

        if top_delta:
            objects[-1].update(shape='wedge',rise_m=top_delta,
                               top_heights_m=[center[2]+low,center[2]+high])

    def cup(center, radius=.05, height=.14, thickness=.005, segments=24):
        node=UsdGeom.Xform.Define(stage,"/Mission/TargetObject")
        node.AddTranslateOp().Set(Gf.Vec3d(*map(float,center)))
        UsdPhysics.RigidBodyAPI.Apply(node.GetPrim()).CreateRigidBodyEnabledAttr(True)
        UsdPhysics.MassAPI.Apply(node.GetPrim()).CreateMassAttr(.2)
        material=UsdShade.Material.Define(stage,"/Mission/TargetObject/Material")
        shader=UsdShade.Shader.Define(stage,"/Mission/TargetObject/Material/Surface")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor",Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(.85,.035,.025))
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),"surface")

        wall_material=UsdShade.Material.Define(stage,"/Mission/TargetObject/WallMaterial")
        wall_shader=UsdShade.Shader.Define(stage,"/Mission/TargetObject/WallMaterial/Surface")
        wall_shader.CreateIdAttr("UsdPreviewSurface")
        wall_shader.CreateInput("diffuseColor",Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(.85,.035,.025))
        wall_shader.CreateInput("roughness",Sdf.ValueTypeNames.Float).Set(.7)
        wall_material.CreateSurfaceOutput().ConnectToSource(wall_shader.ConnectableAPI(),"surface")
        physics_wall=UsdPhysics.MaterialAPI.Apply(wall_material.GetPrim())
        # Idealized grip experiment: keep the contact solver inputs finite.
        wall_mu=1000.0
        physics_wall.CreateStaticFrictionAttr(wall_mu)
        physics_wall.CreateDynamicFrictionAttr(wall_mu)
        physics_wall.CreateRestitutionAttr(0.0)

        def prism(name,polygon,z0,z1,surface_material=material):
            mesh=UsdGeom.Mesh.Define(stage,"/Mission/TargetObject/"+name)
            mesh.CreatePointsAttr([(float(x),float(y),z) for z in (z0,z1) for x,y in polygon])
            n=len(polygon)
            faces=[list(reversed(range(n))),list(range(n,2*n))]
            for i in range(n):
                j=(i+1)%n
                faces.append([i,j,j+n,i+n])
            mesh.CreateFaceVertexCountsAttr([len(f) for f in faces])
            mesh.CreateFaceVertexIndicesAttr([i for f in faces for i in f])
            mesh.CreateSubdivisionSchemeAttr("none")
            UsdPhysics.CollisionAPI.Apply(mesh.GetPrim()).CreateCollisionEnabledAttr(True)
            UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("convexHull")
            UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(surface_material)

        angles=np.arange(segments)*2*np.pi/segments
        ring=np.column_stack([np.cos(angles),np.sin(angles)])
        outer=radius*ring
        inner=(radius-thickness)*ring
        bottom=-height/2
        prism("Base",outer,bottom,bottom+thickness)
        for i in range(segments):
            j=(i+1)%segments
            prism(f"Wall{i:02}",[outer[i],outer[j],inner[j],inner[i]],bottom+thickness,height/2,wall_material)
        objects.append(dict(name="TargetObject",center=list(center),size=[2*radius,2*radius,height],
                            shape="cup",radius_m=radius,height_m=height,wall_m=thickness,
                            mesh_segments=segments,dynamic=True,mass_kg=.2,yaw=0.,
                            wall_friction_static=wall_mu,wall_friction_dynamic=wall_mu,
                            base_friction_static=None,base_friction_dynamic=None))


    def cylinder(name,center,radius,height,segments=64):
        node=UsdGeom.Xform.Define(stage,"/Mission/"+name)
        node.AddTranslateOp().Set(Gf.Vec3d(*map(float,center)))
        angles=np.arange(segments)*2*np.pi/segments
        ring=np.column_stack([radius*np.cos(angles),radius*np.sin(angles)])
        points=[(float(x),float(y),float(z)) for z in [-height/2,height/2] for x,y in ring]
        mesh=UsdGeom.Mesh.Define(stage,str(node.GetPath())+"/Collision")
        mesh.CreatePointsAttr(points)
        faces=[list(reversed(range(segments))),list(range(segments,2*segments))]
        faces.extend([[i,(i+1)%segments,(i+1)%segments+segments,i+segments] for i in range(segments)])
        mesh.CreateFaceVertexCountsAttr([len(f) for f in faces]);mesh.CreateFaceVertexIndicesAttr([i for f in faces for i in f])
        mesh.CreateSubdivisionSchemeAttr("none")
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim()).CreateCollisionEnabledAttr(True)
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("convexHull")
        material=UsdShade.Material.Define(stage,str(node.GetPath())+"/Material")
        shader=UsdShade.Shader.Define(stage,str(node.GetPath())+"/Material/Surface")
        shader.CreateIdAttr("UsdPreviewSurface");shader.CreateInput("diffuseColor",Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(.35,.45,.60))
        shader.CreateInput("roughness",Sdf.ValueTypeNames.Float).Set(.7)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),"surface")
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
        objects.append({"name":name,"center":list(map(float,center)),"size":[2*radius,2*radius,height],
            "shape":"cylinder","radius_m":radius,"height_m":height,"mesh_segments":segments,
            "maximum_radial_mesh_error_m":radius*(1-float(np.cos(np.pi/segments))),"dynamic":False,"mass_kg":None})

    def floor_guide(name,center,size=(.46,.46,.004),color=(.03,.12,.92)):
        node=UsdGeom.Xform.Define(stage,"/Mission/"+name)
        node.AddTranslateOp().Set(Gf.Vec3d(*map(float,center)))
        mesh=UsdGeom.Mesh.Define(stage,str(node.GetPath())+"/Visual")
        x,y,z=np.asarray(size,dtype=float)/2
        mesh.CreatePointsAttr([(-x,-y,-z),(x,-y,-z),(x,y,-z),(-x,y,-z),(-x,-y,z),(x,-y,z),(x,y,z),(-x,y,z)])
        mesh.CreateFaceVertexCountsAttr([4]*6)
        mesh.CreateFaceVertexIndicesAttr([3,2,1,0,4,5,6,7,0,1,5,4,1,2,6,5,2,3,7,6,3,0,4,7])
        mesh.CreateSubdivisionSchemeAttr("none")
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim()).CreateCollisionEnabledAttr(False)
        material=UsdShade.Material.Define(stage,str(node.GetPath())+"/Material")
        shader=UsdShade.Shader.Define(stage,str(node.GetPath())+"/Material/Surface")
        shader.CreateIdAttr("UsdPreviewSurface");shader.CreateInput("diffuseColor",Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        shader.CreateInput("roughness",Sdf.ValueTypeNames.Float).Set(.6)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),"surface")
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
        objects.append({"name":name,"center":list(map(float,center)),"size":list(map(float,size)),
                        "shape":"visual_guide","dynamic":False,"mass_kg":None})

    start=float(rng.uniform(.7,.85));width=float(rng.uniform(1.3,1.6));yaw=float(rng.uniform(-.04,.04))
    cursor=start
    if task=="task02":
        side=float(rng.choice([-1.,1.]))
        p_xs=[cursor+1.05,cursor+3.05,cursor+5.05]
        p_ys=[side*float(rng.uniform(.06,.12)),-side*float(rng.uniform(.66,.74)),side*float(rng.uniform(.66,.74))]
        for i in range(3):
            radius=float(rng.uniform(.16,.22));height=float(rng.uniform(1.1,1.5))
            cylinder(f"Pillar{i}",(p_xs[i],p_ys[i],height/2+.001),radius,height)
        # Side corridor walls prevent bypassing outside the alternating pillar slalom lane.
        lane_lo,lane_hi,lane_half=cursor+.35,cursor+5.75,1.55
        for lname,lsign in (("Left",1),("Right",-1)):
            box(f"BarrierLane{lname}",((lane_lo+lane_hi)/2,lsign*(lane_half+.15),.801),(lane_hi-lane_lo,.30,1.6))
        # Blue visual floor landmarks guide the robot through the middle gaps between pillars.
        floor_guide("VisualGuide0",(p_xs[0]+.15,-side*.65,.003))
        floor_guide("VisualGuide1",(p_xs[1]+.15,side*.30,.003))
        floor_guide("VisualGuide2",(p_xs[2]+.20,-side*.12,.003))
        cursor+=6.90
    elif task=="task06":
        # Keep the three columns on the same physical route as the stairs.
        for i in range(3):
            radius=float(rng.uniform(.16,.24))
            height=float(rng.uniform(1.15,1.5))
            lateral=float(rng.uniform(-.10,.10) if i==0 else (-1)**i*rng.uniform(.32,.48))
            cylinder(f"Pillar{i}",(cursor+.6,lateral,height/2+.001),radius,height)
            cursor+=float(rng.uniform(1.25,1.55))
        cursor+=.7
    elif task=="task07":
        for i in range(3):
            box(f"Pillar{i}",(cursor+i*.85,float((-1)**i*rng.uniform(.35,.6)),.65),(.28,.28,1.3),yaw=yaw)
        cursor+=2.8
    stairs=[];stairs_profile=None
    if task in ["task03","task06"]:
        count=10;tread=float(rng.uniform(.38,.43));rise=.15
        stairs_profile={"ascent_risers":count,"descent_risers":count,"rise_m":rise,
            "height_above_floor_m":count*rise,"tread_m":tread,"platform_m":.8}
        for i in range(count):
            x=cursor+tread/2+i*tread;h=rise*(i+1)
            box(f"stairs_up_{i}",(x,0,h/2+.001),(tread,width,h),texture=True)
            stairs.append({"direction":"up","top_m":h+.001,"x_interval":[x-tread/2,x+tread/2]})
        cursor+=count*tread
        platform=.8
        box("PlatformTop",(cursor+platform/2,0,count*rise/2+.001),(platform,width,count*rise),texture=True)
        cursor+=platform
        for i in range(count-1):
            x=cursor+tread/2;h=rise*(count-i-1)
            box(f"stairs_down_{i}",(x,0,h/2+.001),(tread,width,h),texture=True)
            stairs.append({"direction":"down","top_m":h+.001,"x_interval":[x-tread/2,x+tread/2]});cursor+=tread
        # Last descent is onto the original physical floor.
        stairs.append({"direction":"down","top_m":.001,"x_interval":[cursor,cursor+tread]})
        cursor+=tread+.4
    if task in ["task04","task06"]:
        cursor=build_terrain(terrain_profile,rng,cursor,width,box,cylinder)
    if task=="task06":
        # Solid geometry fills the bypass lanes up to the arena boundary.
        # Keep the narrower opening within every laterally shifted patch.
        entrance=stairs[0]["x_interval"][0]
        for section,lo,hi,opening in (
                ("Columns",start,entrance,2.60),
                ("Course",entrance,cursor-.4,width-.06)):
            half=opening/2
            for side,sign in (("Left",1),("Right",-1)):
                box(f"Barrier{section}{side}",((lo+hi)/2,sign*(5.+half)/2,1.751),
                    (hi-lo,5.-half,3.5))
    target=None
    if task in ["task05","task06"]:
        target=[cursor+.45,float(rng.uniform(-.15,.15)),.58]
        # A real support table and free dynamic object, with no joint or weld.
        box("PlatformTable",(target[0],target[1],.25),(.35,.45,.5),texture=True)
        cup(target)
        cursor+=.8
    goal=[cursor+.45,float(rng.uniform(-.15,.15)),.8]
    box("VisualGoalMarker",goal,(.025,.38,.38),(.035,.85,.025))
    stage.GetRootLayer().Save()
    # The installed visual importer does not recursively discover every
    # referenced mesh; flatten composition without changing any geometry.
    layer=stage.Flatten();composed=Usd.Stage.Open(layer)
    # The ten-riser round trip is longer than the former small staircase.
    # Keep the physical goal and stopping area inside the actual arena.
    arena_end=max(10.,float(np.ceil(goal[0]+2.)))
    if arena_end>10.:
        for name in ["Floor","BackWall","LeftWall","RightWall"]:
            mesh=UsdGeom.Mesh(composed.GetPrimAtPath('/Mission/Arena/'+name))
            points=np.array(mesh.GetPointsAttr().Get(),dtype=float)
            if name=='BackWall':points[:,0]=arena_end
            else:
                previous_end=float(points[:,0].max())
                next_end=max(previous_end,arena_end+1.) if name=='Floor' else arena_end
                points[np.isclose(points[:,0],previous_end),0]=next_end
            mesh.GetPointsAttr().Set([Gf.Vec3f(*p) for p in points])
            mesh.CreateExtentAttr([Gf.Vec3f(*points.min(axis=0)),Gf.Vec3f(*points.max(axis=0))])
    # Newton hides a body's collider geometry once any separate visual mesh
    # exists. Static world shapes share a body, so albedo-only stair tops
    # otherwise hide the floor, walls and risers from RGB-D. Duplicate every
    # enabled collision surface as an exactly matching non-colliding visual.
    colliders=[p.GetPath() for p in composed.Traverse() if p.IsA(UsdGeom.Mesh)
        and p.HasAPI(UsdPhysics.CollisionAPI) and UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get() is not False]
    for collider in colliders:
        visible=Sdf.Path(str(collider)+"_visual")
        Sdf.CopySpec(layer,collider,layer,visible)
        UsdPhysics.CollisionAPI(composed.GetPrimAtPath(visible)).GetCollisionEnabledAttr().Set(False)
    layer.Export(str(directory/"mission_flattened.usda"))
    path=directory/"mission_flattened.usda"
    metadata={"task":task,"seed":seed,"usd":str(path.resolve()),"objects":objects,"stairs":stairs,
        "stairs_profile":stairs_profile,"arena_back_wall_x_m":arena_end,
        "terrain_profile":terrain_profile if task in ('task04','task06') else None,
        "target_initial_position":target,"goal_marker_position":goal,
        "boundary":"Evaluator/simulator only; no online component may open this file",
        "instruction":"find and pick up the red cube" if target else "reach the green visual marker"}
    (directory/"layout_evaluator_only.json").write_text(json.dumps(metadata,indent=2))
    return path,metadata


if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--task",required=True,choices=[f"task{i:02d}" for i in range(1,8)])
    p.add_argument("--seed",type=int,required=True);p.add_argument("--output",type=Path,required=True)
    p.add_argument("--terrain-profile",choices=PROFILES,default="uneven")
    a=p.parse_args()
    print(author(a.task,a.seed,a.output,a.terrain_profile)[0])
