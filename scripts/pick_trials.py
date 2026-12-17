"""Combine immutable source checks, dynamic lift and contact evidence."""
import json
from pathlib import Path
import sys


def report(names):
    lines=['# Task05 双手接近实测','',
           '同一场景种子 702，起始姿态、落脚及执行轨迹按实测记录。各版结果独立，不合并计算通过率。间隙取 25 s 后最小值，接触统计为各手与目标间接触力超过 1 N 的物理采样数。负间隙表示碰撞模型出现微小穿透。','',
           '|运行|左 / 右最小间隙 mm|左 / 右受力采样|双手承重采样|最大关节位置超限 rad|连续抬升 s|证据|',
           '|---|---:|---:|---:|---:|---:|---|']
    for name in names:
        d=Path('results/runs')/name
        def read(file):
            return json.loads((d/(file+'.json')).read_text())
        launch=read('launch_provenance')
        freeze=read('source_freeze')
        assert freeze['files']==len(launch['source_and_binary_sha256']) and not freeze['changed']
        lift=read('object_lift_v1')
        audit=read('summary')['evaluation']
        assert audit['samples']==lift['steps']
        limits=audit['joint_limits']['peak_excess']['position_rad']
        hand=read('hand_contacts')
        gap=read('rubber_hand_clearance')
        assert gap['ankle_check_m']<.001
        mins=' / '.join(f'{v*1000:.3f}' for v in gap['min_gap_m'])
        counts=' / '.join(str(sum(v['samples'] for k,v in hand.items() if k.startswith(side) and '/TargetObject/' in k)) for side in ('left','right'))
        links=' · '.join(f'[{title}](../runs/{name}/{path})' for title,path in
                       [('全身','body.mp4'),('接触','hand_contacts.json'),('抬升','object_lift_v1.json'),('物理','summary.json')])
        lines.append(f"|{name}|{mins}|{counts}|{lift['bilateral_loaded_steps']}|{limits:.6f}|{lift['longest_continuous_hold_s']:.3f}|{links}|")
    return '\n'.join(lines)+'\n'


if __name__=='__main__':
    print(report(sys.argv[1:]))
