#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
experiment_dir=$PWD
source /opt/ros/humble/setup.bash
source /home/changes/perception_ws/install/setup.bash
source "$experiment_dir/../../runtime_ros/install/setup.bash"
source "$experiment_dir/media_install/setup.bash"
set -u
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
python3 record_media.py
