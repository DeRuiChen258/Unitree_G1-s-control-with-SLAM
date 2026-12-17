#!/usr/bin/env bash
# Source this file; do not modify a user's global shell or shared environment.
source /home/violet/WorkSpace/miniconda/etc/profile.d/conda.sh
conda activate unitree_rt
VISUAL_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
VISUAL_LAB_PYTHON="${VISUAL_LAB_PYTHON:-/home/violet/WorkSpace/IDE/Physical_AI/unitree_rl_isaaclab3/bin/python}"
export VISUAL_ROOT VISUAL_LAB_PYTHON
if [ -d "$VISUAL_ROOT/../../Action_research/Action" ]; then
  UNITREE_ACTION_ROOT="$(cd -- "$VISUAL_ROOT/../../Action_research/Action" && pwd)"
  VISUAL_SLAM_ROOT="$(cd -- "$VISUAL_ROOT/../../../SLAM_ORB/SLAM_ORB" && pwd)"
else
  UNITREE_ACTION_ROOT="$VISUAL_ROOT/../Action"
  VISUAL_SLAM_ROOT="$VISUAL_ROOT/../../Visual/SLAM_ORB"
fi
export UNITREE_ACTION_ROOT VISUAL_SLAM_ROOT
export UNITREE_MODEL_DIR="$UNITREE_ACTION_ROOT/Unitree_rl/assets/unitree_model"
export PYTHONPATH="$VISUAL_ROOT/build:$VISUAL_ROOT/python:$UNITREE_ACTION_ROOT/Unitree_rl/unitree_rl_lab/source/unitree_rl_lab${PYTHONPATH:+:$PYTHONPATH}"
# System OpenCV/GDAL require legacy HTTP symbols absent from conda's same-
# SONAME libxml build. Scope the loader choice to this sourced project shell.
if [ -f /usr/lib/x86_64-linux-gnu/libxml2.so.16 ]; then
  export LD_PRELOAD="${LD_PRELOAD:+$LD_PRELOAD:}/usr/lib/x86_64-linux-gnu/libxml2.so.16"
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
