"""Pin the public release and extract deployment values without executing YAML tags."""
import ast
import hashlib
import json
from pathlib import Path
import re
import subprocess
import yaml

ROOT = Path(__file__).resolve().parents[1]
RELEASE = ROOT / '.deps/hiking_official_release/data&model/checkpoints'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def matched(name, value, default=0.):
    if not isinstance(value, dict):
        return float(value)
    matches = [float(v) for pattern, v in value.items() if re.fullmatch(pattern, name)]
    if len(matches) > 1:
        raise ValueError('Ambiguous upstream joint expression: ' + name)
    return matches[0] if matches else default


def main():
    robot_source = ROOT / '.deps/instinct_onboard/instinct_onboard/robot_cfgs.py'
    tree = ast.parse(robot_source.read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'G1_29Dof_TorsoBase')
    attrs = {n.targets[0].id: n.value for n in cls.body if isinstance(n, ast.Assign)}
    names = ast.literal_eval(attrs['sim_joint_names'])
    signs = ast.literal_eval(attrs['joint_signs'].args[0])
    cfg = yaml.load((RELEASE / 'parkour_onboard_preview_stair/params/env.yaml').read_text(), Loader=yaml.BaseLoader)
    observation = cfg['observations']['policy']
    terms = [k for k, v in observation.items() if isinstance(v, dict) and k != 'depth_image']
    expected = ['base_ang_vel', 'projected_gravity', 'velocity_commands', 'joint_pos', 'joint_vel', 'actions']
    if terms != expected or any(int(observation[k]['history_length']) != 8 for k in terms):
        raise ValueError('Unreviewed public observation ABI')
    model_info = {}
    for kind in ['stand_onboard', 'parkour_onboard_preview_stair']:
        model_info[kind] = {}
        for filename in ['exported/actor.onnx', 'exported/0-depth_encoder.onnx', 'params/env.yaml']:
            path = RELEASE / kind / filename
            model_info[kind][filename] = {'path': str(path.relative_to(ROOT)), 'sha256': sha(path)}
    camera = cfg['scene']['camera']; pattern = camera['pattern_cfg']
    depth = observation['depth_image']['params']; stride = int(depth['history_skip_frames'])
    count = int(depth['num_output_frames'])
    out = {'schema': 1, 'source': 'Official public Data & Model release; MLP preview, not the later MoE policy',
        'sim_joint_names': names, 'sim_to_physical_signs': signs,
        'proprio_terms': terms, 'history': 8, 'actor_dt_s': float(camera['update_period']),
        'nominal_sim': [matched(n, cfg['scene']['robot']['init_state']['joint_pos']) for n in names],
        'action_scale': [matched(n, cfg['actions']['joint_pos']['scale'], 1.) for n in names],
        'proprio_scales': {k: (1. if observation[k]['scale'] == 'null' else float(observation[k]['scale'])) for k in terms},
        'depth_history_indices': list(range(-1-stride*(count-1), 0, stride)),
        'depth_history_capacity': int(camera['data_histories']['distance_to_image_plane_noised']),
        'depth_delay_frames': 0, 'depth_delay_scope': 'Deterministic zero-delay endpoint of released [0,1] training range',
        'depth_preprocessing': 'Released simulation: crop, gaussian blur, clip, normalize. No hardware inpainting.',
        'crop': list(map(int, camera['noise_pipeline']['crop_and_resize']['crop_region'])),
        'gaussian_kernel': int(camera['noise_pipeline']['gaussian_blur']['kernel_size']),
        'gaussian_sigma': float(camera['noise_pipeline']['gaussian_blur']['sigma']),
        'depth_range_m': list(map(float, camera['noise_pipeline']['depth_normalization']['depth_range'])),
        'camera': {'offset_position': list(map(float, camera['offset']['pos'])),
            'offset_quaternion_wxyz': list(map(float, camera['offset']['rot'])),
            **{k: float(pattern[k]) for k in ['focal_length', 'horizontal_aperture', 'vertical_aperture']},
            **{k: int(pattern[k]) for k in ['width', 'height']}}, 'models': model_info}
    for field, key in [('kp_sim', 'stiffness'), ('kd_sim', 'damping'), ('armature_sim', 'armature'),
                       ('effort_limit_sim', 'effort_limit_sim'), ('velocity_limit_sim', 'velocity_limit_sim')]:
        values = []
        for n in names:
            owners = [a for a in cfg['scene']['robot']['actuators'].values()
                      if any(re.fullmatch(p, n) for p in a['joint_names_expr'])]
            if len(owners) != 1:
                raise ValueError('Actuator ownership: ' + n)
            values.append(matched(n, owners[0][key]))
        out[field] = values
    repos = {}
    for folder in ['InstinctLab', 'instinct_rl', 'instinct_onboard']:
        path = ROOT / '.deps' / folder
        repos[folder] = {'commit': subprocess.check_output(['git', '-C', str(path), 'rev-parse', 'HEAD'], text=True).strip(),
            'origin': subprocess.check_output(['git', '-C', str(path), 'remote', 'get-url', 'origin'], text=True).strip()}
    out['repositories'] = repos
    path = ROOT / 'configs/hiking_official_release.json'
    path.write_text(json.dumps(out, indent=2)+'\n')
    old = json.loads((ROOT / 'configs/hiking_actor.json').read_text())
    report = {'scope': 'Official release provenance/ABI audit, not physical performance or MoE reproduction',
        'repositories': repos, 'archive': json.loads((ROOT / '.deps/hiking_official_release/download_manifest.json').read_text()),
        'models': model_info, 'config_sha256': sha(path),
        'existing_stair_actor_matches_release': old['actor']['sha256'] == model_info['parkour_onboard_preview_stair']['exported/actor.onnx']['sha256'],
        'existing_depth_encoder_matches_release': old['depth_encoder']['sha256'] == model_info['parkour_onboard_preview_stair']['exported/0-depth_encoder.onnx']['sha256'],
        'corrected_depth_history_indices': out['depth_history_indices'],
        'restored_camera_x_m': out['camera']['offset_position'][0],
        'differences': ['Official training stack uses Isaac Sim 5.1 / Lab 2.3.2; installed stack is Lab3/Newton.',
            'Public release is MLP stand/stair preview, later paper/source uses MoE; no MoE claim.',
            'Simulator IMU has gyro/acceleration only: attitude reconstructed from local gyro and stationary reset prior.',
            'Physical G1 pelvis-root USD requires named waist sign reversal from official TorsoBase config.',
            'Initial pelvis height is computed from own CAD, replacing the torso-root 0.9m reset.',
            'Benchmark commands are explicit operator commands, not autonomous navigation or predefined joint motion.']}
    (ROOT/'results/reports/hiking_official_source_audit_v1.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({k:report[k] for k in ['repositories','existing_stair_actor_matches_release',
        'existing_depth_encoder_matches_release','corrected_depth_history_indices','restored_camera_x_m']},indent=2))


if __name__ == '__main__':
    main()
