"""Offline view only. Original world camera beside recorded G1 joint-state replay."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET
os.environ.setdefault('MUJOCO_GL','egl')
import mujoco as mj
import numpy as np


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def render(run, output, root):
    video=run/'body.mp4'
    source=run/'evaluation.jsonl'
    schema=run/'evaluation.torque_schema.json'
    cad=root/'assets/generated/g1_cad_dynamics.xml'
    manifest=json.loads((run/'launch_provenance.json').read_text())
    if sha(cad)!=manifest['source_and_binary_sha256']['assets/generated/g1_cad_dynamics.xml']:
        raise ValueError('CAD differs from launch snapshot')
    dt=json.loads((run/'episode_config.json').read_text())['physics_dt_s']
    stride=round(.04/dt)
    if abs(stride*dt-.04)>1e-8:
        raise ValueError('Camera and physics timebases are not commensurate')
    probe=['ffprobe','-v','error','-select_streams','v:0','-count_frames','-show_entries',
           'stream=width,height,nb_read_frames,avg_frame_rate','-of','json']
    stream=json.loads(subprocess.check_output(probe+[str(video)]))['streams'][0]
    if (stream['width'],stream['height'],stream['avg_frame_rate'])!=(960,540,'25/1'):
        raise ValueError('Expected original 960x540 25Hz world camera')
    tree=ET.parse(cad)
    world=tree.find('worldbody')
    ET.SubElement(world,'geom',type='plane',size='0 0 .05',pos='0 0 .001',rgba='.25 .32 .39 1',group='1')
    model=mj.MjModel.from_xml_string(ET.tostring(tree.getroot(),encoding='unicode'))
    model.vis.global_.offwidth=480
    model.vis.global_.offheight=540
    model.vis.quality.offsamples=2
    model.vis.quality.shadowsize=1024
    model.vis.rgba.haze[:]=[.08,.12,.16,1.]
    data=mj.MjData(model)
    names=json.loads(schema.read_text())['joint_order']
    columns=[model.joint(n).qposadr[0] for n in names]
    if sorted(columns)!=list(range(7,model.nq)):
        raise ValueError('Incomplete recorded joint order')
    ankle_ids=[model.body(s+'_ankle_roll_link').id for s in ('left','right')]
    camera=mj.MjvCamera()
    camera.distance=2.35
    camera.azimuth=142
    camera.elevation=-10
    opt=mj.MjvOption()
    opt.geomgroup[:]=0
    opt.geomgroup[1]=1
    opt.sitegroup[:]=0
    output.mkdir(parents=True,exist_ok=False)
    movie=output/'world_and_body.mp4'
    graph=("[0:v]drawbox=x=0:y=0:w=iw:h=30:color=black@0.68:t=fill,"
           "drawtext=text='ISAAC LAB   /   ORIGINAL CAMERA':x=16:y=8:fontsize=15:fontcolor=white[left];"
           "[1:v]drawbox=x=0:y=0:w=iw:h=30:color=black@0.68:t=fill,"
           "drawtext=text='G1   /   RECORDED JOINT REPLAY':x=16:y=8:fontsize=15:fontcolor=white[right];"
           "[left][right]hstack=inputs=2:shortest=1[v]")
    cmd=['ffmpeg','-v','error','-n','-i',str(video),'-f','rawvideo','-pix_fmt','rgb24',
         '-s','480x540','-r','25','-i','pipe:0','-filter_complex',graph,'-map','[v]',
         '-an','-c:v','libx264','-threads','3','-crf','17','-pix_fmt','yuv420p',str(movie)]
    peak=0.
    frames=0
    with mj.Renderer(model,height=540,width=480) as renderer, source.open() as trace, subprocess.Popen(cmd,stdin=subprocess.PIPE) as enc:
        for i,line in enumerate(trace):
            if i%stride:continue
            r=json.loads(line)
            if abs(r['timestamp']-((i+1)*dt))>1e-7:
                raise ValueError('Physics trace gap')
            data.qpos[:3]=r['base_position']
            data.qpos[3:7]=np.array(r['base_quaternion_xyzw'])[[3,0,1,2]]
            data.qpos[columns]=r['joint_position']
            mj.mj_forward(model,data)
            error=np.linalg.norm(data.xpos[ankle_ids]-r['ankle_position_world'],axis=1)
            if not np.isfinite(error).all() or max(error)>.001:
                raise ValueError('Recorded ankle mismatch')
            peak=max(peak,float(max(error)))
            camera.lookat[:]=data.qpos[:3]
            camera.lookat[2]=.72
            renderer.update_scene(data,camera=camera,scene_option=opt)
            enc.stdin.write(renderer.render().tobytes())
            frames+=1
    result=json.loads(subprocess.check_output(probe+[str(movie)]))['streams'][0]
    if enc.returncode or frames!=int(stream['nb_read_frames']) or frames!=int(result['nb_read_frames']):
        raise ValueError('Dual stream mismatch')
    report=dict(run=run.name,frames=frames,first_time_s=dt,period_s=.04,peak_ankle_error_m=peak,
                scope='Left: recorded camera. Right: independent G1 CAD forward kinematics of the same timestamps, no obstacle meshes. No new physics or task score.',
                hashes={f.name:sha(f) for f in [cad,source,schema,video,movie]})
    (output/'evidence.json').write_text(json.dumps(report,indent=2)+'\n')
    print(run.name,frames,peak)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    render(args.run,args.output,Path.cwd())
