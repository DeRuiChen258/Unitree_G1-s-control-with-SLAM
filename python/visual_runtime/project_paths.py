"""Locate read-only project dependencies after workspace reorganization."""
import os
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]


def _existing(candidates,description):
    for candidate in candidates:
        if candidate is not None and candidate.is_dir():return candidate.resolve()
    raise FileNotFoundError(description+' not found in the existing workspace layout')


def action_root():
    override=os.environ.get('UNITREE_ACTION_ROOT')
    return _existing([Path(override) if override else None,ROOT.parents[1]/'Action_research/Action',ROOT.parent/'Action'],
        'Read-only original Action project')


def slam_root():
    override=os.environ.get('VISUAL_SLAM_ROOT')
    return _existing([Path(override) if override else None,ROOT.parents[2]/'SLAM_ORB/SLAM_ORB',
        ROOT.parents[1]/'Visual/SLAM_ORB'],'Read-only original ORB-SLAM project')


def original_robot_model():
    return action_root()/'G1_Walk/deploy/g1_deploy/assets/g1_29dof.xml'
