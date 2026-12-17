"""Real egocentric camera sequence and native tracking in Isaac Lab physical simulation."""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--seconds", type=float, default=3.)
    p.add_argument("--seed", type=int, default=42)
    a = p.parse_args()
    if a.output.exists():
        p.error("preserve all runs: output must not exist")
    a.output.mkdir(parents=True)
    import numpy as np
    import torch
    import warp as wp
    import gymnasium as gym
    import isaaclab.sim as sim
    from isaaclab.app import launch_simulation
    from isaaclab.cli import load_external_tasks
    from isaaclab.sensors import CameraCfg, ImuCfg
    from isaaclab_newton.renderers import NewtonWarpRendererCfg
    from isaaclab_tasks.utils import resolve_task_config
    from simulation.world import add_observable_arena
    import visual_native as native
    load_external_tasks()
    cfg, _ = resolve_task_config("Unitree-G1-29dof-Velocity", "rsl_rl_cfg_entry_point", play_mode=True, overrides=[])
    cfg.scene.num_envs=1;cfg.seed=a.seed;cfg.events.push_robot=None
    add_observable_arena(cfg.scene)
    cfg.scene.ego_imu = ImuCfg(prim_path="{ENV_REGEX_NS}/Robot/torso_link", update_period=0.)
    cfg.scene.ego_camera = CameraCfg(
        prim_path="{ENV_REGEX_NS}/Robot/torso_link/ego_camera", update_period=1/15,
        height=240, width=320, data_types=["rgb", "distance_to_image_plane"],
        renderer_cfg=NewtonWarpRendererCfg(), update_latest_camera_pose=True,
        spawn=sim.PinholeCameraCfg(focal_length=14., horizontal_aperture=20.955, clipping_range=(.08,15.)),
        offset=CameraCfg.OffsetCfg(pos=(.12,0,.30),rot=(0,0,0,1),convention="world"))
    started=datetime.now(timezone.utc).isoformat();trace=[];encoder=None
    def tensor(v): return v.torch if hasattr(v,"torch") else v
    with launch_simulation(cfg,{"visualizer":"none","enable_cameras":True}):
        env=gym.make("Unitree-G1-29dof-Velocity",cfg=cfg)
        try:
            env.reset();cam=env.unwrapped.scene["ego_camera"];robot=env.unwrapped.scene["robot"]
            k=tensor(cam.data.intrinsic_matrices)[0].cpu().numpy()
            tracker=native.RgbdVo(float(k[0,0]),float(k[1,1]),float(k[0,2]),float(k[1,2]))
            encoder=subprocess.Popen(["ffmpeg","-hide_banner","-loglevel","error","-n",
                "-f","rawvideo","-pix_fmt","rgb24","-s","320x240","-r",str(1/env.unwrapped.step_dt),
                "-i","pipe:0","-an","-c:v","libx264","-pix_fmt","yuv420p",str(a.output/"ego.mp4")],stdin=subprocess.PIPE)
            last_frame=-1
            for step in range(round(a.seconds/env.unwrapped.step_dt)):
                env.step(torch.zeros(env.unwrapped.action_space.shape,device=env.unwrapped.device))
                rgb=np.ascontiguousarray(tensor(cam.data.output["rgb"])[0].cpu().numpy())
                depth=np.ascontiguousarray(tensor(cam.data.output["distance_to_image_plane"])[0,:,:,0].cpu().numpy())
                encoder.stdin.write(rgb.tobytes())
                frame=int(tensor(cam.frame)[0].item())
                if frame==last_frame:continue
                last_frame=frame
                # Version-bound bridge uses committed sensor update timestamp,
                # not future simulation time or camera world pose.
                ts=float(wp.to_torch(cam._timestamp_last_update)[0].item())
                print("CAPTURE",frame,ts,rgb.shape,str(rgb.dtype),depth.shape,str(depth.dtype),flush=True)
                if trace and ts<=trace[-1]["timestamp"]:
                    continue
                result=tracker.track(rgb,depth,ts);result["T_odom_camera"]=result["T_odom_camera"].tolist()
                result["camera_frame"]=frame
                np.savez_compressed(a.output/f"frame_{frame:05d}.npz",rgb=rgb,depth=depth,intrinsic=k,timestamp=ts)
                trace.append(result)
            encoder.stdin.close();code=encoder.wait(timeout=30);encoder=None
            if code:raise RuntimeError(f"FFmpeg exit {code}")
        finally:
            if encoder:
                encoder.stdin.close();encoder.wait(timeout=30)
            env.close()
    (a.output/"tracking.json").write_text(json.dumps(trace,indent=2))
    summary={"started_utc":started,"ended_utc":datetime.now(timezone.utc).isoformat(),"seed":a.seed,
             "run_id":a.output.name,"scope":"physical_egocentric_tracking_diagnostic",
             "frames":len(trace),"tracking":sum(x["valid"] for x in trace),
             "max_features":max((x["features"] for x in trace),default=0),
             "mission_success":False}
    (a.output/"summary.json").write_text(json.dumps(summary,indent=2));print(json.dumps(summary))


if __name__=="__main__": main()
