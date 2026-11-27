#!/usr/bin/env bash
# Isolated Gazebo only. First use --shadow; no physical robot.
set -eo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
base=${1:?output directory required}; mode=${2:---shadow}
case "$mode" in --shadow) dry=true; shadow=true;; --motion) dry=false; shadow=false;; *) echo 'mode must be --shadow or --motion' >&2; exit 2;; esac
mkdir -p "$base"; base=$(cd "$base" && pwd)
source /opt/ros/humble/setup.bash
source /home/changes/perception_ws/install/setup.bash
source "${SA_SIM_INSTALL:-$root/runtime_ros/install}/setup.bash"
export PYTHONPATH="$root/sa_srm_mpc_ros:$root:${PYTHONPATH:-}" ROS_DOMAIN_ID=230 ROS_LOCALHOST_ONLY=1 GAZEBO_MASTER_URI=http://127.0.0.1:14637
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
launcher=''; recorder=''
cleanup() {
  [ -z "$launcher" ] || kill -INT -- "-$launcher" 2>/dev/null || true
  [ -z "$recorder" ] || kill -INT "$recorder" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT
for scene in ${SA_SCENES:-crossing dual mixed}; do
  out="$base/$scene"; mkdir -p "$out"
  if [ -e "$out/recording.jsonl" ]; then echo "refusing to overwrite $out" >&2; exit 2; fi
  export ROS_LOG_DIR="$out/ros_logs" GAZEBO_LOG_PATH="$out/gazebo_logs"
  names=(r3_a); if [ "$scene" = dual ]; then names=(r3_a r3_b); fi
  trial_seconds=${SA_TRIAL_SECONDS:-55}
  python3 "$root/sa_srm_mpc_ros/tools/moving_lidar_record.py" --output "$out/recording.jsonl" --names "${names[@]}" --seconds "$((trial_seconds + 15))" > "$out/recorder.log" 2>&1 & recorder=$!
  setsid ros2 launch sa_srm_mpc_gazebo lidar_closed_loop.launch.py stage1_root:="$root" scene:="$scene" dry_run:="$dry" shadow_mode:="$shadow" trace_path:="$out/controller.jsonl" > "$out/launch.log" 2>&1 & launcher=$!
  for ((i=0;i<trial_seconds*2;i++)); do
    if [ -f "$out/controller.jsonl" ] && rg -q '"event": "goal_reached"' "$out/controller.jsonl"; then break; fi
    if ! kill -0 "$launcher" 2>/dev/null; then break; fi
    sleep .5
  done
  kill -INT -- "-$launcher" 2>/dev/null || true
  kill -INT "$recorder" 2>/dev/null || true
  wait "$launcher" 2>/dev/null || true; wait "$recorder" 2>/dev/null || true
  launcher=''; recorder=''
  if [ -s "$out/controller.jsonl" ] && [ -s "$out/recording.jsonl" ]; then
    python3 "$root/sa_srm_mpc_ros/tools/evaluate_lidar_closed_loop.py" "$out" --output "$out/summary.json"
  fi
done
