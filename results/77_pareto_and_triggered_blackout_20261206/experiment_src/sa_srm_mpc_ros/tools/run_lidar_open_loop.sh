#!/usr/bin/env bash
# Isolated no-drive collection. Build simulation packages first; see stage report.
set -eo pipefail
scene=${1:?scene must be crossing, dual or occlusion_cross}
out=${2:?output directory required}
case "$scene" in crossing) names=(r3_a);; dual|occlusion_cross) names=(r3_a r3_b);; *) echo 'scene must be crossing, dual or occlusion_cross' >&2; exit 2;; esac
root=$(cd "$(dirname "$0")/../.." && pwd)
mkdir -p "$out"; out=$(cd "$out" && pwd)
source /opt/ros/humble/setup.bash
source /home/changes/perception_ws/install/setup.bash
source "${SA_SIM_INSTALL:-$root/runtime_ros/install}/setup.bash"
set -u
export PYTHONPATH="$root/sa_srm_mpc_ros:$root:${PYTHONPATH:-}" ROS_LOG_DIR=/tmp/sa_ros_logs GAZEBO_LOG_PATH=/tmp/sa_gazebo_logs
export ROS_DOMAIN_ID=230 ROS_LOCALHOST_ONLY=1 GAZEBO_MASTER_URI=http://127.0.0.1:14637
cleanup() { jobs -pr | xargs -r kill 2>/dev/null || true; wait 2>/dev/null || true; }
trap cleanup EXIT
models=$(IFS=,; echo "${names[*]}")
ros2 launch sa_srm_mpc_gazebo r1_isolated.launch.py stage1_root:="$root" observation_models:="$models" gui:=false dry_run:=true shadow_mode:=true > "$out/gazebo.log" 2>&1 &
ros2 launch sa_srm_mpc_gazebo lidar_detection.launch.py stage2_root:="$root" > "$out/lidar.log" 2>&1 &
sleep 9
python3 "$root/sa_srm_mpc_ros/tools/lidar_record.py" --output "$out/recording.jsonl" --names "${names[@]}" --seconds 30 > "$out/recorder.log" 2>&1 &
recorder=$!
python3 "$root/sa_srm_mpc_ros/tools/r3_gazebo_obstacles.py" --scene "$scene" --seconds 27 --physical-collision > "$out/obstacles.log" 2>&1 &
wait "$recorder"
python3 "$root/sa_srm_mpc_ros/tools/lidar_evaluate.py" "$out/recording.jsonl" --output "$out/metrics.json"
