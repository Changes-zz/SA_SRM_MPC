source /opt/ros/humble/setup.bash
source /home/changes/Research/perception_ws/install/setup.bash
source /home/changes/Research/SA_SRM_MPC/runtime_ros/install/setup.bash
export SA78_ROOT=/home/changes/Research/SA_SRM_MPC/results/78_advisor_presentation_videos
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export TMPDIR="$SA78_ROOT/tmp" ROS_HOME="$SA78_ROOT/ros_home" XDG_CACHE_HOME="$SA78_ROOT/cache" MPLCONFIGDIR="$SA78_ROOT/mpl"
export GIT_OPTIONAL_LOCKS=0
