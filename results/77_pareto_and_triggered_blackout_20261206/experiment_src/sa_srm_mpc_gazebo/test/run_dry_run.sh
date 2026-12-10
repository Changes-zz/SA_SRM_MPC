#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
set +u
source /opt/ros/humble/setup.bash
source /home/changes/科研/algorithms_ws/install/setup.bash
source /tmp/sa_lease_install/setup.bash
set -u
export ROS_DOMAIN_ID=215 ROS_LOCALHOST_ONLY=1 GAZEBO_MASTER_URI=http://127.0.0.1:14592
export ROS_LOG_DIR=/tmp/sa_lease_ros_logs GAZEBO_LOG_PATH=/tmp/sa_lease_gazebo_logs
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out="$root/results/r1_lease_investigation_20261114"
setsid ros2 launch sa_srm_mpc_gazebo lease_dry_run.launch.py > "$out/final_dry_run_gazebo.log" 2>&1 &
lease_pid=$!
trap 'kill -TERM -- -"$lease_pid" 2>/dev/null || true; wait "$lease_pid" 2>/dev/null || true' EXIT
sleep 5
timeout 40 python3 "$root/sa_srm_mpc_gazebo/test/lease_dry_run_probe.py" "$out/final_dry_run_events.jsonl"
timeout 35 python3 "$root/sa_srm_mpc_gazebo/test/crash_boundary_probe.py" "$out/crash_boundary_events.jsonl"
