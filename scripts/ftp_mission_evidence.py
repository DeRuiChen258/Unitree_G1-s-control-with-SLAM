"""Independent Newton cup contact and visual evidence. Never feeds the controller."""
import argparse
import json
from pathlib import Path
import subprocess
import numpy as np
from scipy.spatial.transform import Rotation

DIGITS=('thumb','index','middle','ring','little')


def inspect(run):
    count=streak=longest=table_hits=0
    peaks=np.zeros(5)
    max_depth=0.
    samples=[]
    with (run/'physics_audit/contacts.jsonl').open() as stream:
        for line in stream:
            record=json.loads(line)
            count+=1
            pose=record['object_pose_xyz_xyzw']
            center=np.array(pose[:3])
            axis=Rotation.from_quat(pose[3:]).as_matrix()[:,2]
            gap=center[2]-.5-.07*abs(axis[2])-.05*np.linalg.norm(axis[:2])
            palm=other=table=0.
            load=np.zeros(5)
            hit=False
            for c in record['contacts']:
                a,b=c['a'],c['b']
                if '/Robot/' in b:
                    a,b=b,a
                    sign=-1
                else:
                    sign=1
                if '/Robot/' not in a:
                    continue
                hand=a.split('/Robot/')[1].split('/')[0]
                if '/PlatformTable/' in b:
                    hit|=c['penetration_m']>0 or any(c['force_world_N'])
                    table=max(table,c['penetration_m'])
                if '/TargetObject/' not in b:
                    continue
                max_depth=max(max_depth,c['penetration_m'])
                f=np.array(c['force_world_N'])*sign
                delta=center-c['position_world']
                if hand in ('left_base_link','left_palm_force_sensor') and b.endswith('/Base') and abs(delta@axis-.07)<.004:
                    palm+=f[2]
                else:
                    other+=f[2]
                if '/Wall' in b and hand.startswith('right_') and hand.split('_')[1] in DIGITS:
                    radial=delta-(delta@axis)*axis
                    pressure=sign*np.dot(c['normal_world'],radial)/max(np.linalg.norm(radial),1.e-9)
                    if pressure>.7:
                        load[DIGITS.index(hand.split('_')[1])]+=max(0.,f@radial/max(np.linalg.norm(radial),1.e-9))
            table_hits+=hit
            peaks=np.maximum(peaks,load)
            ok=gap>.09 and palm>max(.981,other) and np.all(load>.05) and not hit
            streak=streak+1 if ok else 0
            longest=max(longest,streak)
            samples.append([record['timestamp'],gap,palm,other,table,*load])
    data=np.array(samples)
    np.savez_compressed(run/'ftp_contacts.npz',samples=data,fields=['t','gap_m','palm_N','other_N','table_depth_m',*DIGITS])
    dt=np.diff(data[:,0])
    if not np.allclose(dt,.001) or not np.isfinite(data).all():
        raise ValueError('Invalid or incomplete 1 kHz series')
    five=data[:,5:].min(axis=1)>.05
    spans=np.flatnonzero(np.diff(np.r_[0,five,0]))
    five_hold=float((spans[1::2]-spans[::2]).max(initial=0))*.001
    report=dict(five_digit_hold_s=five_hold,simultaneous_steps=int(five.sum()),samples=count,longest_load_and_clearance_s=longest*.001,peak_inward_N=dict(zip(DIGITS,peaks.tolist())),
                peak_palm_N=float(data[:,2].max()),peak_gap_m=float(data[:,1].max()),final_gap_m=float(data[-1,1]),
                robot_table_samples=table_hits,peak_table_depth_m=float(data[:,4].max()),peak_cup_depth_m=max_depth,
                scope='Contact and load diagnostic only. Separate bore, pose and full physics checks required.')
    (run/'ftp_contact_report.json').write_text(json.dumps(report,indent=2))
    print(report)


def video(run):
    files=[run/f'{key}.mp4' for key in ('body','ego')]
    info=[]
    for file in files:
        raw=subprocess.check_output(['ffprobe','-v','error','-select_streams','v:0','-show_entries','stream=width,height,nb_frames,r_frame_rate','-of','json',str(file)])
        info.append(json.loads(raw)['streams'][0])
    assert info[0]['nb_frames']==info[1]['nb_frames'] and all(s['r_frame_rate']=='25/1' for s in info)
    print(info)
    subprocess.run(['ffmpeg','-v','error','-y','-i',str(files[0]),'-i',str(files[1]),'-filter_complex',
                    '[1:v]scale=720:540[ego];[0:v][ego]hstack=inputs=2[out]','-map','[out]','-c:v','libx264','-preset','veryfast',
                    '-crf','17','-pix_fmt','yuv420p',str(run/'dual_view.mp4')],check=True)
    n=int(info[0]['nb_frames'])
    frames=sorted(set([0,n//2,max(0,n-1)]+[i for i in (725,800,875,950,1025) if i<n]))
    for i in frames:
        subprocess.run(['ffmpeg','-v','error','-y','-ss',str(i/25),'-i',str(run/'dual_view.mp4'),'-frames:v','1','-q:v','2',str(run/f'process_{i}.jpg')],check=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('run',type=Path)
    parser.add_argument('--video-only',action='store_true')
    args=parser.parse_args()
    if not args.video_only:
        inspect(args.run)
    video(args.run)
