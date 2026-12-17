"""Actual source robot/physics with sensor-only visual positions.

This explicit MuJoCo source-case reproduction is separate from Isaac Lab task
acceptance. Gait/control source is unchanged. Scene/model/data never enter the
controller: only recorded RGB-D, virtual IMU/encoders/foot loads do.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT));os.environ.setdefault('MUJOCO_GL','egl')


def make_world(output,seed,source_course=False,high_resolution_terrain=False):
    import mujoco as mj
    from simulation.mission_assets import author
    if source_course:
        (output/'scene_evaluator_only').mkdir()
        layout={'objects':[],'boundary':'Simulator/evaluator only; never an actor input'}
    else:_,layout=author('task03',seed,output/'scene_evaluator_only')
    from visual_runtime.project_paths import original_robot_model
    original=original_robot_model().resolve()
    tree=ET.parse(original);xml=tree.getroot();compiler=xml.find('compiler')
    compiler.set('meshdir',str(original.parent/'meshes'))
    ET.SubElement(xml,'option',timestep='.005')
    visual=xml.find('visual')
    if visual is None:visual=ET.SubElement(xml,'visual')
    ET.SubElement(visual,'global',offwidth='960',offheight='540')
    asset=xml.find('asset')
    ET.SubElement(asset,'texture',name='visual_checker',type='2d',builtin='checker',width='512',height='512',rgb1='.18 .21 .24',rgb2='.7 .73 .76')
    ET.SubElement(asset,'material',name='visual_ground',texture='visual_checker',texrepeat='8 8',texuniform='true')
    world=xml.find('worldbody')
    ET.SubElement(world,'light',pos='0 0 8',dir='0 0 -1',directional='true',diffuse='.8 .8 .8',ambient='.3 .3 .3')
    ET.SubElement(world,'geom',name='floor',type='plane',size='20 4 .1',pos='0 0 0' if source_course else '0 0 .001',material='visual_ground',friction='.8 .005 .0001')
    for obj in layout['objects']:
        marker=obj['name']=='VisualGoalMarker'
        attrs={'name':obj['name'],'type':'box','pos':' '.join(map(str,obj['center'])),
            'size':' '.join(map(str,np.array(obj['size'])/2)),
            'quat':' '.join(map(str,[np.cos(obj['yaw']/2),0,0,np.sin(obj['yaw']/2)])),
            'rgba':'0 1 0 1' if marker else '.55 .6 .65 1','friction':'.8 .005 .0001'}
        if marker:attrs.update(contype='0',conaffinity='0')
        else:attrs['material']='visual_ground'
        ET.SubElement(world,'geom',**attrs)
    for name,position,size in [('back',[13.,0,2.],[.1,3.,2.]),('left',[5.,3.,2.],[8.,.1,2.]),('right',[5.,-3.,2.],[8.,.1,2.])]:
        ET.SubElement(world,'geom',name='visual_wall_'+name,type='box',pos=' '.join(map(str,position)),size=' '.join(map(str,size)),material='visual_ground')
    cameras=[]
    for name,body,offset,pitch,focal in [('head','torso_link',[.12,0,.30],.35,14.),('terrain','torso_link',[.12,0,.30],1.0,12.)]:
        width,height=(640,480) if name=='terrain' and high_resolution_terrain else (320,240)
        fx=width*focal/20.955;fovy=np.degrees(2*np.arctan(height/(2*fx)))
        optical=Rotation.from_euler('y',pitch).as_matrix()@np.array([[0,0,1],[-1,0,0],[0,-1,0.]])
        xyzw=Rotation.from_matrix(optical@np.diag([1.,-1.,-1.])).as_quat()
        link=next(n for n in world.iter('body') if n.get('name')==body)
        ET.SubElement(link,'camera',name='visual_'+name,pos=' '.join(map(str,offset)),quat=' '.join(map(str,xyzw[[3,0,1,2]])),fovy=str(fovy))
        cameras.append({'name':'visual_'+name,'body':body,'offset':offset,'pitch':pitch,'width':width,'height':height,
            'K':np.array([[fx,0,(width-1)/2],[0,fx,(height-1)/2],[0,0,1.]])})
    path=output/'scene_evaluator_only/source_robot_scene.xml';tree.write(path,encoding='unicode')
    if source_course:
        import importlib.util
        import yaml
        from visual_runtime.wbc_source_reference import source_components
        cls,_,_=source_components();source=Path(cls.plan.__code__.co_filename).parent
        module_spec=importlib.util.spec_from_file_location('original_wbc_terrain_builder',source/'terrain.py')
        terrain_module=importlib.util.module_from_spec(module_spec);module_spec.loader.exec_module(terrain_module)
        config=yaml.safe_load((source.parents[1]/'configs/complex_terrain.yaml').read_text())
        spec=mj.MjSpec.from_file(str(path));finish,sections=terrain_module.add_terrain(spec,'course',config['terrain'],seed)
        stairs=[(name,a,b) for name,a,b in sections if name.startswith('stairs_') and name!='stairs_top']
        last=.5*(stairs[-1][1]+stairs[-1][2]);goal_x=last+.30+.4
        spec.worldbody.add_geom(name='VisualGoalMarker',type=mj.mjtGeom.mjGEOM_BOX,pos=[goal_x,0.,.8],size=[.0125,.19,.19],
            rgba=[0.,1.,0.,1.],contype=0,conaffinity=0)
        path.write_text(spec.to_xml());model=spec.compile()
        layout.update(source_course=True,terrain_config=config['terrain'],sections=sections,goal_marker_position=[goal_x,0.,.8],
            stairs=[{'name':name,'x_interval':[a,b],'top_m':config['terrain']['stair_levels'][i]*config['terrain']['stair_height']} for i,(name,a,b) in enumerate(stairs)])
        (output/'scene_evaluator_only/layout_evaluator_only.json').write_text(json.dumps(layout,indent=2)+'\n')
    else:model=mj.MjModel.from_xml_path(str(path))
    data=mj.MjData(model)
    model.vis.map.znear=.001;model.vis.map.zfar=10.
    return original,model,data,cameras,layout


def encoder(path,width,height,fps):
    return subprocess.Popen(['ffmpeg','-hide_banner','-loglevel','error','-n','-f','rawvideo','-pix_fmt','rgb24',
        '-s',f'{width}x{height}','-r',str(fps),'-i','pipe:0','-an','-c:v','libx264','-pix_fmt','yuv420p',str(path)],stdin=subprocess.PIPE)


def original_scene_options():
    import mujoco as mj
    options=mj.MjvOption();options.geomgroup[3:5]=1  # Original WBC Recorder setting.
    return options


def refresh_sample_state(model,data):
    """Refresh derived virtual sensors/contacts at the integrated state time.

    mj_step leaves derived arrays at its pre-integration state. The actor's
    encoders, IMU, contact loads and rendered images must share one timestamp.
    mj_forward does not integrate or write commands/external forces.
    """
    import mujoco as mj
    mj.mj_forward(model,data)


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--seed',type=int,default=702);ap.add_argument('--seconds',type=float,default=80.)
    ap.add_argument('--source-course',action='store_true',help='Unchanged original WBC terrain builder/config, separate from the variable-tread Isaac Lab task')
    ap.add_argument('--high-resolution-terrain',action='store_true',help='Diagnostic 640x480/1cm visual profile; not a demonstrated motion improvement')
    ap.add_argument('--landing-calibration',type=Path,help='User-authorized camera/encoder measured forward landing reference calibration')
    ap.add_argument('--dynamic-landing-compensation',action='store_true',help='Update next unstarted source position from synchronized visual/encoder landing residuals')
    ap.add_argument('--lateral-terrain-alignment',action='store_true',help='Map original signed lateral lanes about a currently measured paired stair-side midline')
    ap.add_argument('--geometric-support-preview',action='store_true',help='Supply observed support positions to original COM preview and compensated numeric positions to original foot action')
    ap.add_argument('--same-foot-alignment',action='store_true',help='Use the preceding same-foot measured touchdown midline and tracking error for continued descent')
    ap.add_argument('--entry-only',action='store_true',help='Correct the first two descending treads only. Repeat the original action from the locked second position.')
    ap.add_argument('--descent-refinements',type=Path,help='Measured per-tread XY refinements after the two-tread entrance')
    ap.add_argument('--observed-exit-plane',action='store_true',help='Map original ground collection onto a measured long plane adjoining the final tread')
    ap.add_argument('--fixed-v90-tail',action='store_true',help='Fixed distance calibration for the original 702 staircase only')
    ap.add_argument('--memory-seconds',type=float,default=0.,help='Optional visual-only keyframe history in seconds')
    args=ap.parse_args();out=args.output.resolve()
    if args.memory_seconds!=0 and not .32<=args.memory_seconds<=10:
        ap.error('Invalid terrain memory duration')
    if args.fixed_v90_tail:
        if (not args.source_course or args.seed!=702 or args.high_resolution_terrain or
                args.landing_calibration or args.descent_refinements or args.observed_exit_plane):
            ap.error('Use --source-course --seed 702 with the built-in v90 calibration')
        args.entry_only=True
        args.landing_calibration=ROOT/'configs/entry_v68.json'
        args.descent_refinements=ROOT/'configs/descent_progressive_v90.json'
    if out.exists() or not np.isfinite(args.seconds) or args.seconds<=0:ap.error('New output and positive duration required')
    if args.entry_only and not args.source_course:ap.error('Regular original course required')
    if args.entry_only:
        args.lateral_terrain_alignment=True
        args.dynamic_landing_compensation=True
    out.mkdir(parents=True)
    import mujoco as mj
    from visual_runtime.original_case_controller import OriginalCaseVisionController
    from visual_runtime.wbc_source_reference import source_posture
    from visual_runtime.vision import VisionWorker
    from visual_runtime.camera_initialization import initial_camera_geometry
    from visual_runtime.evidence import RecordStream,ArrayStream
    from simulation.provenance import capture
    from scripts.run_wbc_stairs_reference import ReferenceAudit
    original,model,data,cameras,layout=make_world(out,args.seed,args.source_course,args.high_resolution_terrain)
    joints=model.actuator_trnid[:,0];qi=model.jnt_qposadr[joints];vi=model.jnt_dofadr[joints]
    names=[model.joint(int(j)).name for j in joints];feet=[model.body(s+'_ankle_roll_link').id for s in ['left','right']]
    data.qpos[qi]=source_posture(names);data.qpos[2]=.8;mj.mj_forward(model,data)
    lowest=min(data.xpos[b][2]+(data.xmat[b].reshape(3,3)@np.array([.035,0,-.035]))[2] for b in feet)
    data.qpos[2]+=(0. if args.source_course else .001)-lowest;mj.mj_forward(model,data)
    calibration=json.loads(args.landing_calibration.read_text()) if args.landing_calibration else None
    if calibration and calibration.get('entry_only') and not args.entry_only:ap.error('Entry calibration requires --entry-only')
    if calibration is not None and (calibration['method'] not in ['MEDIAN_CURRENT_CAMERA_EDGE_CENTRE_MINUS_MEASURED_SOLE_X',
        'FIRST_DESCENDING_CAMERA_ENCODER_REQUIRED_REFERENCE_PER_FOOT','TERRAIN_TRANSITION_CAMERA_ENCODER_REQUIRED_REFERENCE']
        or calibration['direction']!='ORIGINAL_SOURCE_DESCENT_ONLY'):raise ValueError('Landing calibration schema')
    controller=OriginalCaseVisionController(names,np.max(abs(model.actuator_ctrlrange),axis=1),.005,original,
        landing_forward_offset_m=calibration['forward_offset_m'] if calibration else 0.,
        dynamic_landing_compensation=args.dynamic_landing_compensation,
        landing_offset_priors_m=[calibration['per_side_diagnostic_m'][str(side)] for side in range(2)]
            if args.dynamic_landing_compensation and calibration and 'per_side_diagnostic_m' in calibration else None,
        landing_context_offsets_m=calibration.get('terrain_transition_offsets_m')
            if args.dynamic_landing_compensation and calibration else None,
        lateral_terrain_alignment=args.lateral_terrain_alignment,
        lateral_reference_offsets_by_side_m=calibration.get('lateral_reference_offsets_by_side_m') if args.lateral_terrain_alignment and calibration else None,
        geometric_support_preview=args.geometric_support_preview,same_foot_alignment=args.same_foot_alignment,
        touchdown_height_bias_m=calibration.get('vertical_offset_m',0.) if calibration else 0.,
        lane_transfer=calibration.get('lane_transfer') if calibration else None,entry_only=args.entry_only,
        second_trim_m=calibration.get("second_trim_m") if calibration else None)
    if args.descent_refinements:
        if not args.entry_only:ap.error('Descent refinements require the calibrated entrance')
        refinements=json.loads(args.descent_refinements.read_text())
        if refinements.get('source')!='RGBD_ENCODER_LANDING_RESIDUAL':raise ValueError('Measured calibration required')
        values={int(k):np.asarray(v,float) for k,v in refinements['trim_by_descent_ordinal_m'].items()}
        if any(k<3 or v.shape!=(2,) or not np.isfinite(v).all() or abs(v[0])>.15 or abs(v[1])>.085 for k,v in values.items()):
            raise ValueError('Descent calibration bounds')
        controller.terrain_task.descent_refinements=values
        controller.terrain_task.fresh_descent_geometry=bool(refinements.get('fresh_descent_geometry',False))
        fresh_ordinals=set(map(int,refinements.get('fresh_descent_geometry_ordinals',())))
        lateral_ordinals=set(map(int,refinements.get('lateral_alignment_ordinals',())))
        geometry_gains={int(k):float(v) for k,v in refinements.get('fresh_descent_geometry_gains_by_ordinal',{}).items()}
        if (any(k not in values for k in fresh_ordinals|lateral_ordinals|set(geometry_gains))
            or any(not np.isfinite(v) or not 0.<v<=1. for v in geometry_gains.values())):
            raise ValueError('Ordinal terrain refresh requires a valid measured position refinement and gain')
        controller.terrain_task.fresh_descent_geometry_ordinals=fresh_ordinals
        height_only=set(map(int,refinements.get('height_only_ordinals',())))
        if not height_only<=fresh_ordinals:raise ValueError('Height-only update requires a current tread observation')
        controller.terrain_task.height_only_ordinals=height_only
        controller.terrain_task.fresh_descent_geometry_gains_by_ordinal=geometry_gains
        controller.terrain_task.lateral_alignment_ordinals=lateral_ordinals
        if lateral_ordinals:controller.terrain_task.lateral_terrain_alignment=True
        releases={int(k):float(v) for k,v in refinements.get('release_after_previous_end_s',{}).items()}
        if any(k not in values or not np.isfinite(v) or not .15<=v<=.5 for k,v in releases.items()):raise ValueError('Visual release range')
        controller.terrain_task.descent_refinement_release_s=releases
        exit_offset=float(refinements.get('exit_plane_forward_offset_m',0.))
        if not np.isfinite(exit_offset) or abs(exit_offset)>.15:raise ValueError('Visual return-plane position offset range')
        controller.terrain_task.exit_plane_forward_offset_m=exit_offset
        controller.terrain_task.refresh_return_ground_geometry=bool(refinements.get('refresh_return_ground_geometry',False))
    controller.terrain_task.observed_exit_plane=args.observed_exit_plane
    if args.fixed_v90_tail:
        fixed=json.loads((ROOT/'configs/v90_fixed_distances.json').read_text())
        offsets=np.asarray([fixed['offsets_from_v90_m'][i] for i in ('8','9')],float)
        floors=np.asarray(fixed['floor_references_case_m'],float)
        if (fixed['seed']!=args.seed or offsets.shape!=(2,2) or floors.shape!=(2,3)
                or not np.isfinite(offsets).all() or not np.isfinite(floors).all()
                or np.max(abs(offsets))>.05 or not 32.5<fixed['floor_queue_s']<34.1):
            raise ValueError('Invalid fixed v90 distances')
        controller.terrain_task.fixed_v90=fixed
        controller.terrain_task.descent_refinements[8]=np.zeros(2)
        controller.terrain_task.descent_refinement_release_s[8]=.35
    from visual_runtime.descent_entry import FrameRelease
    release=FrameRelease() if args.entry_only else None
    trace=RecordStream(out/'control');controller.plan_trace=RecordStream(out/'planning')
    proprio=RecordStream(out/'proprioception')
    rgbstream=ArrayStream(out/'head_rgb.bin',(240,320,3),dtype=np.uint8,units='RGB8')
    depthstream=ArrayStream(out/'head_depth.bin',(240,320))
    terrain_shape=(cameras[1]['height'],cameras[1]['width'])
    terrainstream=ArrayStream(out/'terrain_depth.bin',terrain_shape)
    navigation_grid=(-1.,-2.,.01,1600,400) if args.high_resolution_terrain else (-1.,-3.,.02,900,300)
    worker=VisionWorker(cameras[0]['K'],out/'vision',navigation_grid=navigation_grid,terrain_shape=terrain_shape,snapshot_geometry=True,stair_pitch_correction=True,
        lateral_terrain_alignment=args.lateral_terrain_alignment,memory_seconds=args.memory_seconds)
    controller.navigation_map=worker.map;controller.free_space=worker.free_space
    robot=SimpleNamespace(model=model,data=data,names=names,joint_limits=model.jnt_range[joints],
        motor_limits=model.actuator_ctrlrange,feet=feet,root=model.body('pelvis').id,qi=qi,vi=vi)
    audit=ReferenceAudit(robot,out)
    capture(ROOT,out/'launch_provenance.json')
    (out/'source_case_profile.json').write_text(json.dumps({'scope':'Original source robot in MuJoCo, actual RGB-D and sensor-only source execution; not Isaac Lab or full system acceptance',
        'source_model':str(original),'model_sha256':hashlib.sha256(original.read_bytes()).hexdigest(),'mass_kg':float(model.body_mass.sum()),
        'physics_dt_s':.005,'controller_dt_s':.005,'source_gait_config':controller.case_executor.robot.configuration,
        'sample_timing':'mj_forward after each mj_step; encoders, virtual IMU, contacts and RGB-D at the integrated timestamp',
        'high_resolution_terrain_diagnostic':args.high_resolution_terrain,
        'geometry_consumer':'Owned map snapshot and raw RGB-D upper-plane silhouette edges from both same-frame cameras',
        'descending_edge_method':'Calibrated 3D same-plane half-pixel silhouette; measured lateral span; unknown edges rejected',
        'visual_pitch_correction':'Per-frame measured horizontal tread normals to odom gravity, optical-right pitch only; camera origin/control pose unchanged',
        'entry_only':args.entry_only,'camera_release_delay_s':release.delay if release else 0.,
        'descent_refinements':refinements if args.descent_refinements else None,
        'observed_exit_plane':args.observed_exit_plane,
        'fixed_v90_tail':controller.terrain_task.fixed_v90,
        'landing_position_calibration':calibration,
        'dynamic_landing_compensation':args.dynamic_landing_compensation,'lateral_terrain_alignment':args.lateral_terrain_alignment,
        'geometric_support_preview':args.geometric_support_preview,'same_foot_alignment':args.same_foot_alignment,
        'navigation_grid_x_y_resolution_width_height':list(navigation_grid),
        'terrain_profile':'Original WBC add_terrain/config unchanged' if args.source_course else 'Seeded Task03 variable-tread scene',
        'camera_intrinsics':[c['K'].tolist() for c in cameras],'cameras':[{k:v for k,v in c.items() if k!='K'} for c in cameras],
        'actor_inputs':'Only virtual accelerometer/gyro, joint encoders, foot load/contact, real rendered RGB-D; no model/data/scene handles'},indent=2)+'\n')
    renderer=mj.Renderer(model,height=240,width=320);body=mj.Renderer(model,height=540,width=960)
    terrain_renderer=mj.Renderer(model,height=terrain_shape[0],width=terrain_shape[1]) if args.high_resolution_terrain else renderer
    if terrain_renderer is not renderer:terrain_renderer.enable_depth_rendering()
    scene_options=original_scene_options()
    follow=mj.MjvCamera();follow.azimuth=138;follow.elevation=-16;follow.distance=3.05
    body_encoder=encoder(out/'body.mp4',960,540,25);ego_encoder=encoder(out/'ego.mp4',320,240,12.5)
    failure=None;complete=False;frames=0;sequence=0
    try:
        # Startup perception is completed on the initial sensor sample before
        # the first motion tick. Once integration starts it never waits for a
        # camera frame. This removes asynchronous first-result clock jitter.
        started=time.perf_counter()
        base,views,boxes=initial_camera_geometry(controller.model,data.qpos[qi].copy(),data.qvel[vi].copy(),cameras)
        renderer.disable_depth_rendering();renderer.update_scene(data,camera=cameras[0]['name'],scene_option=scene_options)
        rgb=renderer.render().copy();renderer.enable_depth_rendering();depth=renderer.render().copy().astype(np.float32)
        terrain_renderer.update_scene(data,camera=cameras[1]['name'],scene_option=scene_options)
        terrain_depth=terrain_renderer.render().copy().astype(np.float32);sequence=1
        rgbstream.append(rgb,0.,sequence);depthstream.append(depth,0.,sequence);terrainstream.append(terrain_depth,0.,sequence)
        worker.submit({'timestamp':0.,'sequence':sequence,'rgb':rgb,'depth':depth,'T_odom_base':base,
            'T_base_camera':np.linalg.inv(base)@views[0],'T_odom_camera':views[0],'terrain_depth':terrain_depth,
            'terrain_intrinsic':cameras[1]['K'],'terrain_timestamp':0.,'T_odom_terrain':views[1],'self_geometry_boxes':boxes})
        ego_encoder.stdin.write(rgb.tobytes());initial=None
        while initial is None:
            if worker.failure:raise RuntimeError(worker.failure)
            if time.perf_counter()-started>20.:raise TimeoutError('Initial RGB-D geometry did not finish before motion initialization')
            initial=worker.latest()
            if initial is None:time.sleep(.005)
        controller.consume_vision(initial,0.)
        (out/'visual_initialization.json').write_text(json.dumps({'scope':'Sensor-only initialization before first motion/integration tick',
            'timestamp_s':0.,'wall_seconds':time.perf_counter()-started,'first_result_sequence':initial['sequence'],
            'physics_started':False,'control_estimator_written':False,'all_later_frames_nonblocking':True},indent=2)+'\n')
        for step in range(round(args.seconds/.005)):
            now=float(data.time);loads=np.zeros(2)
            for i in range(data.ncon):
                contact=data.contact[i];a,b=model.geom_bodyid[contact.geom]
                if (a==0)==(b==0):continue
                foot=b if a==0 else a
                if foot not in feet:continue
                force=np.zeros(6);mj.mj_contactForce(model,data,i,force)
                world_force=contact.frame.reshape(3,3).T@force[:3]*(1. if a==0 else -1.)
                loads[feet.index(foot)]+=max(0.,world_force[2])
            packet={'timestamp':now,'joint_pos':data.qpos[qi].copy(),'joint_vel':data.qvel[vi].copy(),
                'imu_acc':data.sensor('imu_acc').data.copy(),'imu_gyro':data.sensor('imu_gyro').data.copy(),
                'foot_contact':(loads>5).astype(np.int32),'foot_load':loads}
            proprio.append({k:v.tolist() if isinstance(v,np.ndarray) else v for k,v in packet.items()})
            completed=worker.latest()
            controller.consume_vision(release.poll(completed,now) if release else completed,now)
            torque,row=controller.update(packet);trace.append(row)
            if step>0 and step%16==0:
                sequence+=1;renderer.disable_depth_rendering();renderer.update_scene(data,camera=cameras[0]['name'],scene_option=scene_options);rgb=renderer.render().copy()
                renderer.enable_depth_rendering();depth=renderer.render().copy().astype(np.float32)
                terrain_renderer.update_scene(data,camera=cameras[1]['name'],scene_option=scene_options)
                terrain_depth=terrain_renderer.render().copy().astype(np.float32)
                rgbstream.append(rgb,now,sequence);depthstream.append(depth,now,sequence);terrainstream.append(terrain_depth,now,sequence)
                head,down=cameras
                base,base_camera,camera=controller.camera_transform(head['body'],np.array(head['offset']),head['pitch'])
                _,_,terrain=controller.camera_transform(down['body'],np.array(down['offset']),down['pitch'])
                worker.submit({'timestamp':now,'sequence':sequence,'rgb':rgb,'depth':depth,'T_odom_base':base,
                    'T_base_camera':base_camera,'T_odom_camera':camera,'terrain_depth':terrain_depth,
                    'terrain_intrinsic':cameras[1]['K'],'terrain_timestamp':now,'T_odom_terrain':terrain,
                    'self_geometry_boxes':controller.model.self_geometry_boxes()})
                ego_encoder.stdin.write(rgb.tobytes())
            data.ctrl[:]=torque;mj.mj_step(model,data);refresh_sample_state(model,data);audit.sample()
            if step%8==0:
                follow.lookat[:]=[data.qpos[0]+.25,data.qpos[1],max(.55,data.qpos[2])+.1]
                body.update_scene(data,camera=follow,scene_option=scene_options);body_encoder.stdin.write(body.render().tobytes());frames+=1
            if step%200==0:print('SOURCE_VISUAL',round(data.time,3),'observed',len(controller.terrain_task.goals),
                'loaded_steps',row['gait_completed_steps'],'phase',row['terrain_task']['phase'],flush=True)
            if controller.task_complete:complete=True;break
        if not complete:failure={'type':'Timeout','message':'Visual source-case target not reached within requested time'}
    except Exception as error:
        import traceback
        failure={'type':type(error).__name__,'message':str(error),'traceback':traceback.format_exc()};print(failure['traceback'],flush=True)
    finally:
        try:worker.close()
        except Exception as error:
            failure=failure or {'type':type(error).__name__,'message':'Vision shutdown: '+str(error)}
        for stream in [trace,controller.plan_trace,proprio,rgbstream,depthstream,terrainstream]:stream.close()
        for process in [body_encoder,ego_encoder]:
            process.stdin.close()
            if process.wait(timeout=30):raise RuntimeError('Source-case video encoding failed')
        if terrain_renderer is not renderer:terrain_renderer.close()
        renderer.close();body.close();physics=audit.close()
        summary={'scope':'Original source robot/physics + sensor-only visual positions, not Isaac Lab/full system acceptance',
            'seed':args.seed,'simulated_seconds':float(data.time),'failure':failure,'controller_declared_complete':complete,
            'completed_steps':controller.terrain_task.completed_steps,'physics':physics,'body_video_frames':frames,
            'vision_frames':len(worker.trace),'source_wbc_last_status':controller.case_executor.qp,'full_system_acceptance':False}
        (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary),flush=True)
    return 0 if complete else 1


if __name__=='__main__':raise SystemExit(main())
