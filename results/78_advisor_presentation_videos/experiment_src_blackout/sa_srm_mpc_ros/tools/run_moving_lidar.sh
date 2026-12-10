#!/usr/bin/env bash
set -eo pipefail
scene=${1:?}
root=$(cd "$(dirname "$0")/../.." && pwd)
base=${2:?output directory required}
mkdir -p "$base"
base=$(cd "$base" && pwd)
out=$base/$scene
mkdir -p "$out"
if [ -e "$out/recording.jsonl" ]; then echo "refusing to overwrite $out/recording.jsonl" >&2; exit 2; fi
source /opt/ros/humble/setup.bash
source /home/changes/perception_ws/install/setup.bash
source "$root/runtime_ros/install/setup.bash"
export PYTHONPATH="$root/sa_srm_mpc_ros:$root:${PYTHONPATH:-}" ROS_LOG_DIR="$out/ros_logs" GAZEBO_LOG_PATH="$out/gazebo_logs" ROS_DOMAIN_ID=230 ROS_LOCALHOST_ONLY=1 GAZEBO_MASTER_URI=http://127.0.0.1:14637
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
config_root="$root"; static=''; mode="$scene"; names=(r3_a)
if [ "$scene" = mixed ]; then config_root="$base/mixed_config";
mkdir -p "$config_root"
cp "$root/config.yaml" "$config_root/config.yaml"
cp "$root/results/26_mixed_final_20261124/config_root/integration_config.yaml" "$config_root/integration_config.yaml"
for name in environment integration mpc prediction risk sa_srm_mpc_ros settings.py; do ln -sfn "$root/$name" "$config_root/$name"; done; static='1.65,0.6,0.2'; mode=crossing; fi
if [ "$scene" = dual ]; then names=(r3_a r3_b); fi
cleanup() {
  for pid in ${launcher:-} ${lidar:-}; do kill -INT -- "-$pid" 2>/dev/null || true; done
  [ -z "${recorder:-}" ] || kill -INT "$recorder" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT
python3 "$root/sa_srm_mpc_ros/tools/moving_lidar_record.py" --output "$out/recording.jsonl" --names "${names[@]}" --seconds 90 > "$out/recorder.log" 2>&1 & recorder=$!
setsid ros2 launch sa_srm_mpc_gazebo lidar_detection.launch.py stage2_root:="$root" > "$out/lidar.log" 2>&1 & lidar=$!
extra=()
if [ -n "$static" ]; then extra+=("static_cylinder:=$static"); fi
setsid ros2 launch sa_srm_mpc_gazebo r3_demo.launch.py stage1_root:="$config_root" scene:="$mode" goal_x:=2.0 goal_y:=0.0 speed_limit:=0.4 solve_budget:=0.15 "${extra[@]}" trace_path:="$out/controller.jsonl" gui:=false rviz:=false > "$out/launch.log" 2>&1 & launcher=$!
for ((i=0;i<150;i++)); do
  if [ -f "$out/controller.jsonl" ] && rg -q '"event": "goal_reached"' "$out/controller.jsonl"; then echo goal_reached > "$out/outcome.txt"; sleep 2; break; fi
  if ! kill -0 "$launcher" 2>/dev/null; then echo launch_exited > "$out/outcome.txt"; break; fi
  sleep .5
done
if [ ! -e "$out/outcome.txt" ]; then echo timed_out > "$out/outcome.txt"; fi
printf 'scene=%s outcome=%s\n' "$scene" "$(cat "$out/outcome.txt")"
