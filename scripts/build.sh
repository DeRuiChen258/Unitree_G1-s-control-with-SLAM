#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "$0")/env.sh"
cd "$VISUAL_ROOT"
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DPython_EXECUTABLE="$CONDA_PREFIX/bin/python" -DVISUAL_CUDA=ON \
  -DCMAKE_CUDA_ARCHITECTURES=120 -DCMAKE_CUDA_HOST_COMPILER=/usr/bin/g++-14
cmake --build build -j 4
ctest --test-dir build --output-on-failure
python tests/test_pipeline.py
python tests/test_observations.py
