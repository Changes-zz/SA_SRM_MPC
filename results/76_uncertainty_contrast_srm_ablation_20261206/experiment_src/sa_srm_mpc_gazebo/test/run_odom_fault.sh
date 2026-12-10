#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
set +u
source /opt/ros/humble/setup.bash
source /home/changes/科研/algorithms_ws/install/setup.bash
source /tmp/sa_lease_install/setup.bash
set -u
export ROS_DOMAIN_ID=218 ROS_LOCALHOST_ONLY=1 GAZEBO_MASTER_URI=http://127.0.0.1:14595
export ROS_LOG_DIR=/tmp/sa_lease_ros_logs GAZEBO_LOG_PATH=/tmp/sa_lease_gazebo_logs
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out="$root/results/r1_lease_investigation_20261114"
setsid ros2 launch sa_srm_mpc_gazebo lease_dry_run.launch.py enable_shadow_controller:=true \
  odom_topic:=/sa_srm_mpc/test_odom stage1_root:="$root" \
  trace_path:="$out/odom_fault_controller_trace.jsonl" > "$out/odom_fault_gazebo.log" 2>&1 &
lease_pid=$!
trap 'kill -TERM -- -"$lease_pid" 2>/dev/null || true; wait "$lease_pid" 2>/dev/null || true' EXIT
timeout 30 python3 "$root/sa_srm_mpc_gazebo/test/shadow_odom_fault_probe.py" \
  "$out/odom_fault_controller_trace.jsonl" "$out/odom_fault_events.jsonl"
