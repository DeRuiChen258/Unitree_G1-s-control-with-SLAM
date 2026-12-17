"""Bounded real Isaac Lab smoke, NOT a mission or successful locomotion test.

Only default joint position targets are used; ground truth is kept in this
independent diagnostics process. No SDK/DDS imports or network motion paths.
"""
import argparse
import json
from pathlib import Path
import time
import subprocess


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", action="store_true")
    parser.add_argument("--steps", type=int, default=20)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("output exists; choose a new path to retain prior evidence")
    if args.record and not args.camera:
        parser.error("--record requires --camera")
    if not 1 <= args.steps <= 500:
        parser.error("steps must be in [1,500]")
    import torch
    import numpy as np
    from isaaclab.app import launch_simulation
    from isaaclab.cli import load_external_tasks
    from isaaclab_tasks.utils import resolve_task_config
    import gymnasium as gym
    import isaaclab.sim as sim_utils
    from isaaclab.sensors import CameraCfg, ImuCfg
    load_external_tasks()
    cfg, _ = resolve_task_config("Unitree-G1-29dof-Velocity", "rsl_rl_cfg_entry_point", play_mode=True, overrides=[])
    cfg.scene.num_envs = 1
    cfg.sim.device = "cuda:0"
    cfg.seed = 42
    cfg.events.push_robot = None
    cfg.scene.ego_imu = ImuCfg(prim_path="{ENV_REGEX_NS}/Robot/torso_link", update_period=0.)
    if args.camera:
        from isaaclab_newton.renderers import NewtonWarpRendererCfg
        # Isaac Lab 3.0 uses XYZW. world convention looks forward +X, up +Z.
        cfg.scene.ego_camera = CameraCfg(
            prim_path="{ENV_REGEX_NS}/Robot/torso_link/ego_camera",
            update_period=1 / 15, height=240, width=320,
            data_types=["rgb", "distance_to_image_plane"],
            renderer_cfg=NewtonWarpRendererCfg(),
            update_latest_camera_pose=True,
            spawn=sim_utils.PinholeCameraCfg(focal_length=24., horizontal_aperture=20.955, clipping_range=(.1, 15.)),
            offset=CameraCfg.OffsetCfg(pos=(.12, 0., .30), rot=(0., 0., 0., 1.), convention="world"))
    start = time.perf_counter()
    with launch_simulation(cfg, {"visualizer": "none", "enable_cameras": args.camera}):
        env = gym.make("Unitree-G1-29dof-Velocity", cfg=cfg)
        encoder = None
        try:
            env.reset()
            robot = env.unwrapped.scene["robot"]
            args.output.parent.mkdir(parents=True, exist_ok=True)
            video_path = args.output.with_suffix(".mp4")
            if args.record:
                if video_path.exists():
                    raise RuntimeError("Refusing to overwrite existing video")
                encoder = subprocess.Popen(["ffmpeg", "-hide_banner", "-loglevel", "error", "-n",
                    "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "320x240", "-r", str(1 / env.unwrapped.step_dt),
                    "-i", "pipe:0", "-an", "-c:v", "libx264", "-pix_fmt", "yuv420p", str(video_path)],
                    stdin=subprocess.PIPE)
            sensor_trace = []
            def tensor(value):
                return value.torch if hasattr(value, "torch") else value
            for index in range(args.steps):
                env.step(torch.zeros(env.unwrapped.action_space.shape, device=env.unwrapped.device))
                imu = env.unwrapped.scene["ego_imu"].data
                sample = {"sim_time": (index + 1) * env.unwrapped.step_dt,
                          "imu_acc": tensor(imu.lin_acc_b)[0].cpu().tolist(),
                          "imu_gyro": tensor(imu.ang_vel_b)[0].cpu().tolist()}
                if args.camera:
                    camera = env.unwrapped.scene["ego_camera"]
                    rgb = tensor(camera.data.output["rgb"])[0].cpu().numpy()
                    depth = tensor(camera.data.output["distance_to_image_plane"])[0, :, :, 0].cpu().numpy()
                    sample["valid_depth_fraction"] = float(((depth > .1) & (depth < 15.) & np.isfinite(depth)).mean())
                    if encoder:
                        encoder.stdin.write(rgb[:, :, :3].astype(np.uint8).tobytes())
                sensor_trace.append(sample)
            report = {"scope": "physics_sensor_smoke_only", "steps": args.steps,
                      "step_dt": env.unwrapped.step_dt, "wall_seconds": time.perf_counter() - start,
                      "joint_names": robot.joint_names, "finite_joints": bool(torch.isfinite(robot.data.joint_pos.torch).all()),
                      "physics": str(type(cfg.sim.physics)), "mission_pass": False}
            if args.camera:
                camera = env.unwrapped.scene["ego_camera"]
                report["rgb_shape"] = list(camera.data.output["rgb"].shape)
                depth = camera.data.output["distance_to_image_plane"]
                report["depth_shape"] = list(depth.shape)
                report["finite_depth_fraction"] = float(torch.isfinite(depth).float().mean())
                report["valid_depth_fraction"] = sensor_trace[-1]["valid_depth_fraction"]
                report["renderer"] = "NewtonWarpRenderer; not Isaac Sim RTX/Kit"
                report["depth_semantics"] = "optical-axis meters; background zero invalid"
                np.savez_compressed(args.output.with_suffix(".npz"), rgb=rgb,
                    depth=tensor(camera.data.output["distance_to_image_plane"])[0].cpu().numpy(),
                    intrinsic=tensor(camera.data.intrinsic_matrices)[0].cpu().numpy())
            report["sensor_trace"] = sensor_trace
            if encoder:
                encoder.stdin.close()
                code = encoder.wait(timeout=30)
                encoder = None
                if code:
                    raise RuntimeError(f"FFmpeg failed: {code}")
                report["video"] = str(video_path)
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(report, indent=2))
            print(json.dumps(report))
        finally:
            if encoder:
                if encoder.stdin and not encoder.stdin.closed:
                    encoder.stdin.close()
                encoder.wait(timeout=30)
            env.close()


if __name__ == "__main__":
    main()
