#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
source /home/changes/Research/perception_ws/install/setup.bash
source /home/changes/Research/SA_SRM_MPC/runtime_ros/install/setup.bash
export SA71_ROOT=/home/changes/Research/SA_SRM_MPC/results/71_isolated_engineering_fixes_20261205
export PYTHONPATH="$SA71_ROOT/experiment_src:/home/changes/Research/SA_SRM_MPC:${PYTHONPATH:-}"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export TMPDIR="$SA71_ROOT/tmp" ROS_HOME="$SA71_ROOT/ros_home" MPLCONFIGDIR="$SA71_ROOT/mpl" XDG_CACHE_HOME="$SA71_ROOT/tmp/cache"
export PYTEST_ADDOPTS="-o cache_dir=$SA71_ROOT/pytest_cache --basetemp=$SA71_ROOT/tmp/pytest"
export GIT_OPTIONAL_LOCKS=0
