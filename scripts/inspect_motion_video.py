"""Decode an original MP4 and extract unmodified process frames for visual review."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('video',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    a=parser.parse_args();video=a.video.resolve();out=a.output.resolve()
    if out.exists():parser.error('New evidence directory required')
    probe=subprocess.run(['ffprobe','-v','error','-select_streams','v:0','-count_frames',
        '-show_entries','stream=width,height,nb_read_frames,duration,avg_frame_rate','-of','json',str(video)],
        check=True,capture_output=True,text=True)
    stream=json.loads(probe.stdout)['streams'][0];duration=float(stream['duration'])
    if duration<=0 or int(stream['nb_read_frames'])<1:raise ValueError('Empty motion video')
    subprocess.run(['ffmpeg','-v','error','-threads','1','-i',str(video),'-f','null','-'],check=True)
    out.mkdir(parents=True)
    times=[duration*(.05+.9*i/5) for i in range(6)]
    for i,timestamp in enumerate(times):
        subprocess.run(['ffmpeg','-v','error','-n','-ss',f'{timestamp:.8f}','-i',str(video),
            '-frames:v','1',str(out/f'frame{i:02d}.png')],check=True)
    subprocess.run(['ffmpeg','-v','error','-n','-framerate','1','-i',str(out/'frame%02d.png'),
        '-vf','tile=3x2','-frames:v','1',str(out/'process_frames.png')],check=True)
    report={'scope':'Original MP4 full decode and real frame extraction; no generated/synthesized motion',
        'source_mp4':str(video),'sha256':hashlib.sha256(video.read_bytes()).hexdigest(),'video_stream':stream,
        'full_decode_pass':True,'frame_timestamps_s':times,'process_image':'process_frames.png',
        'body_visibility_review':'PENDING: inspect actual frames for head/hands/feet/terrain and occlusion',
        'physics_or_task_acceptance':False}
    (out/'video_integrity_and_frames.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
