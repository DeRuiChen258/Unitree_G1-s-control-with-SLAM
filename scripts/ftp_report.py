"""Rebuild the FTP development comparison from complete episode records."""
import json
from pathlib import Path

root=Path(__file__).resolve().parents[1]
lines=['# G1 双手持杯实验','',
       '每行对应一次 Isaac Lab 独立运行。净空与载荷共同保持要求杯底高于桌面 90 mm，五指各向内施力超过 0.05 N，左掌提供过半竖向载荷并超过 0.981 N，且整机无碰桌。该时长仅作开发诊断，完整验收还要检查碰撞、关节、视觉和任务结束状态。缺失项以 — 表示。','',
       '|实验|结束原因|完成步数|末次闭合腕角误差 °|五指同时施力 s|五指与左掌共同保持 s|碰桌时长 s|手杯最大压入 mm|录像|',
       '|---|---|---:|---:|---:|---:|---:|---:|---|']
for run in sorted((root/'results/runs').glob('ftp_m[0-9]*'),key=lambda p:int(p.name[5:])):
    def load(name):
        path=run/(name+'.json')
        if path.is_file():
            return json.loads(path.read_text())
    summary=load('summary')
    if not summary:
        continue
    closed=[r for r in (load('ftp_tracking') or []) if r['phase']=='CLOSE']
    angle=f"{closed[-1]['error_deg'][1]:.2f}" if closed else '—'
    audit=load('ftp_contact_report')
    fingers=hold=table=depth='—'
    if audit:
        fingers=f"{audit['five_digit_hold_s']:.3f}"
        hold=f"{audit['longest_load_and_clearance_s']:.3f}"
        table=f"{audit['robot_table_samples']/1000:.3f}"
        depth=f"{audit['peak_cup_depth_m']*1000:.3f}"
    reason=(summary.get('failure') or {}).get('message','任务结束，待核验')
    physics=load('physics_audit/summary')
    if physics and physics['contact_capacity_hit']:
        reason='接触容量耗尽，接触结果无效。'+reason
        fingers=hold=table=depth='—'
    video='—' 
    for filename,label in [('dual_view.mp4','双视角'),('body.mp4','旁观')]:
        if (run/filename).is_file():
            video=f'[{label}](../runs/{run.name}/{filename})'
            break
    if (run/'contact_timeline.png').exists():
        video+=f' · [受力图](../runs/{run.name}/contact_timeline.png)'
    lines.append(f"|{run.name}|{reason}|{summary['completed_steps']}|{angle}|{fingers}|{hold}|{table}|{depth}|{video}|")
(root/'results/reports/ftp_missions.md').write_text('\n'.join(lines)+'\n')
