"""Independent raw camera, source archive and continuous MP4 integrity checks."""
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import zipfile
from fractions import Fraction
import numpy as np


def digest(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for chunk in iter(lambda:f.read(1024*1024),b''):h.update(chunk)
    return h.hexdigest()


def verify_sensors(run,require_policy_depth=True):
    run=Path(run);records={};headers={}
    names=['head_rgb','head_depth','terrain_depth']
    if require_policy_depth or (run/'policy_depth.schema.json').exists() or (run/'policy_depth.bin').exists():names.append('policy_depth')
    for name in names:
        path=run/(name+'.bin');schema=json.loads((run/(name+'.schema.json')).read_text())
        size=16+int(np.prod(schema['shape']))*np.dtype(schema['dtype']).itemsize
        if schema['header_bytes']!=16 or schema['frame_bytes']!=size or schema['frames']<1 or path.stat().st_size!=size*schema['frames']:
            raise ValueError('Raw sensor size/schema: '+name)
        pairs=[]
        with path.open('rb') as f:
            for _ in range(schema['frames']):
                ts,sequence=struct.unpack('<dQ',f.read(16))
                if not np.isfinite(ts) or ts<0 or (pairs and (ts<=pairs[-1][0] or sequence<=pairs[-1][1])):
                    raise ValueError('Raw sensor time/sequence: '+name)
                pairs.append((ts,sequence));f.seek(size-16,1)
        headers[name]=pairs;records[name]=dict(frames=len(pairs),first_timestamp=pairs[0][0],last_timestamp=pairs[-1][0],sha256=digest(path))
    if headers['head_rgb']!=headers['head_depth']:raise ValueError('RGB/depth pairing')
    if headers['head_depth']!=headers['terrain_depth']:raise ValueError('Head/terrain canonical acquisition pairing')
    return dict(pass_integrity=True,scope='Raw recording integrity and camera acquisition pairing only',
                policy_depth_required=bool(require_policy_depth),streams=records)


def verify_archive(root,run):
    p=json.loads((Path(run)/'launch_provenance.json').read_text());archive=Path(root)/p['source_and_binary_archive']
    if digest(archive)!=p['archive_sha256']:raise ValueError('Source archive SHA256')
    with zipfile.ZipFile(archive) as z:
        manifest=json.loads(z.read('snapshot_manifest.json'))['source_and_binary_sha256']
        if manifest!=p['source_and_binary_sha256']:raise ValueError('Launch/archive source manifests differ')
        for name,sha in manifest.items():
            if hashlib.sha256(z.read(name)).hexdigest()!=sha:raise ValueError('Source archive member '+name)
    return dict(pass_integrity=True,source_tree_sha256=p['source_tree_sha256'],archive_sha256=p['archive_sha256'],members=len(manifest))


def verify_held_rgb(run, schema, stream, end):
    """Verify the 25 Hz recorder using every 12.5 Hz acquisition and the launch encoder."""
    import tempfile
    raw = Path(run) / 'head_rgb.bin'
    count = int(schema['frames'])
    frames = int(stream['nb_read_frames'])
    height, width = int(stream['height']), int(stream['width'])
    size = height * width * 3
    if (schema.get('shape') != [height, width, 3] or schema.get('dtype') != '|u1'
            or schema.get('header_bytes') != 16 or schema.get('frame_bytes') != size + 16
            or not raw.is_file() or raw.stat().st_size != (size + 16) * count
            or not (0 < end - (frames - 1) * .04 <= .040001)):
        raise ValueError('Invalid held RGB stream or stop time')
    with tempfile.TemporaryDirectory() as directory:
        replay = Path(directory) / 'ego.mp4'
        cmd = ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-n', '-f', 'rawvideo',
               '-pix_fmt', 'rgb24', '-s', f'{width}x{height}', '-r', '25', '-i', 'pipe:0',
               '-an', '-c:v', 'libx264', '-pix_fmt', 'yuv420p', str(replay)]
        with raw.open('rb') as source, subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
            for i in range(count):
                t, seq = struct.unpack('<dQ', source.read(16))
                if not np.isfinite(t) or abs(t - i * .08) > 1e-6 or seq != i + 1:
                    raise ValueError('Invalid held RGB timestamp or sequence')
                rgb = source.read(size)
                proc.stdin.write(rgb * min(2, frames - 2 * i))
        if proc.returncode or digest(replay) != digest(Path(run) / 'ego.mp4'):
            raise ValueError('Held RGB replay differs from recorded MP4')
    return dict(status='EXACT_25HZ_HOLD_REENCODE_SHA256', raw_camera_frames=count,
                mp4_frames=frames, held_frames=frames-count)


def verify_video(run,simulated_seconds,*,body=False):
    path=Path(run)/('body.mp4' if body else 'ego.mp4')
    probe=subprocess.run(['ffprobe','-v','error','-select_streams','v:0','-count_frames','-show_entries',
        'stream=width,height,nb_read_frames,duration,avg_frame_rate','-of','json',str(path)],capture_output=True,text=True)
    decode=subprocess.run(['ffmpeg','-v','error','-threads','1','-i',str(path),'-f','null','-'],capture_output=True,text=True)
    if probe.returncode or decode.returncode:raise ValueError('MP4 probe/decode: '+probe.stderr+decode.stderr)
    stream=json.loads(probe.stdout)['streams'][0];duration=float(stream['duration'])
    fps=float(Fraction(stream['avg_frame_rate']))
    if not np.isfinite(fps) or fps<=0:raise ValueError('Invalid video frame rate')
    period=1./fps
    if path.stat().st_size<=0 or int(stream['nb_read_frames'])<1 or abs(duration-simulated_seconds)>period+1e-6:
        raise ValueError('Continuous video/physics duration mismatch')
    schema=Path(run)/'head_rgb.schema.json';alignment=None
    if not body and schema.is_file():
        sensor_schema=json.loads(schema.read_text())
        raw_frames=int(sensor_schema['frames']);video_frames=int(stream['nb_read_frames'])
        difference=raw_frames-video_frames
        if difference==0:
            alignment={'status':'EXACT_FRAME_MATCH','raw_camera_frames':raw_frames,'mp4_frames':video_frames}
        elif fps == 25 and video_frames in (2 * raw_frames - 1, 2 * raw_frames):
            alignment = verify_held_rgb(run, sensor_schema, stream, simulated_seconds)
        elif difference==1:
            # The acquisition loop can record a final RGB-D packet at the
            # simulation stop time after the MP4 writer has emitted its last
            # frame. Accept that boundary sample only when the raw stream is
            # structurally complete and its final timestamp is the stop time.
            # Larger/interior gaps remain evidence failures.
            raw_path=Path(run)/'head_rgb.bin'
            header_bytes=int(sensor_schema.get('header_bytes',0))
            frame_bytes=int(sensor_schema.get('frame_bytes',0))
            expected_size=raw_frames*frame_bytes
            if (not raw_path.is_file() or header_bytes!=16 or frame_bytes<16 or raw_path.stat().st_size!=expected_size):
                raise ValueError('Video/raw camera frame count mismatch')
            with raw_path.open('rb') as f:
                f.seek((raw_frames-1)*frame_bytes)
                terminal_timestamp,_=struct.unpack('<dQ',f.read(16))
            if not np.isfinite(terminal_timestamp) or abs(terminal_timestamp-simulated_seconds)>1e-6:
                raise ValueError('Video/raw camera frame count mismatch')
            alignment={'status':'ONE_UNENCODED_TERMINAL_CAMERA_SAMPLE','raw_camera_frames':raw_frames,
                'mp4_frames':video_frames,'terminal_sensor_timestamp_s':terminal_timestamp,
                'simulated_seconds':simulated_seconds}
        else:raise ValueError('Video/raw camera frame count mismatch')
    return dict(pass_integrity=True,sha256=digest(path),stream=stream,simulated_seconds=simulated_seconds,
                frame_period_s=period,raw_camera_alignment=alignment,
                scope='Complete file decoded; integrity is separate from motion success')
