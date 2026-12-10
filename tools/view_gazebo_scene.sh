#!/usr/bin/env bash
# Visualize a validated simulation scene with motion enabled and a matching RViz.
set -eo pipefail

usage() {
  cat <<'EOF'
Usage: bash tools/view_gazebo_scene.sh [mixed|crossing|dual|occlusion|scene1_static|demo_rectangular]

  mixed             scene1: one moving cylinder + one static cylinder (default)
  crossing          scene1: one moving cylinder crossing the corridor
  dual              scene1: two moving cylinders
  occlusion         scene1: a moving cylinder behind the L wall
  scene1_static     scene1: static walls, straight motion from (0,0) to (2,0)
  demo_rectangular  small room: motion from (-4,-1) to (-1,-1)

Opens Gazebo and RViz with dry_run=false and shadow_mode=false.
Close RViz or press Ctrl+C to stop this launch group.
Automatically selects an unused ROS domain (prefers 230) and Gazebo port (prefers 11473).
Optional fixed values: SA_VIEW_ROS_DOMAIN (228..232), SA_VIEW_GAZEBO_PORT (1024..65535).
Parameter comparison: SA_VIEW_MPC_ROOT (independent config/code root), SA_VIEW_SPEED_LIMIT (m/s).
EOF
}

scene=${1:-mixed}
if [[ "$scene" == --help || "$scene" == -h ]]; then usage; exit 0; fi
case "$scene" in
  mixed|crossing|dual|occlusion|scene1_static|demo_rectangular) ;;
  *) usage >&2; exit 2 ;;
esac
if (( $# > 1 )); then usage >&2; exit 2; fi

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root"
mpc_root=${SA_VIEW_MPC_ROOT:-$root}
if [[ ! -f "$mpc_root/config.yaml" || ! -f "$mpc_root/integration_config.yaml" || ! -f "$mpc_root/mpc/mpc_solver.py" ]]; then
  echo 'SA_VIEW_MPC_ROOT 缺少 MPC 配置或代码。' >&2; exit 2
fi
if [[ -n "${SA_VIEW_SPEED_LIMIT:-}" ]]; then
  /usr/bin/python3 - "$SA_VIEW_SPEED_LIMIT" <<'PY'
import math, sys
try:
    value = float(sys.argv[1])
    assert math.isfinite(value) and 0 < value <= 1
except (ValueError, AssertionError):
    raise SystemExit('SA_VIEW_SPEED_LIMIT 须在 (0, 1] m/s 内。')
PY
fi
if [[ -z "${DISPLAY:-}" && -z "${WAYLAND_DISPLAY:-}" ]]; then
  echo '请在有图形桌面的终端运行，以便打开 Gazebo 和 RViz。' >&2
  exit 1
fi
if [[ ! -f /opt/ros/humble/setup.bash || ! -f "$root/runtime_ros/install/setup.bash" ]]; then
  echo '缺少 ROS Humble 或本项目 overlay，请先按 README 构建。' >&2
  exit 1
fi
# The allocator execs this script with the same PID, keeping session locks open
# until this viewer and its children exit. It never stops an existing world.
if [[ "${SA_VIEW_SESSION_OWNER:-}" != "$$" ]]; then
  exec /usr/bin/python3 "$root/tools/scene_video/view_session.py" "$root" "$scene"
fi
source /opt/ros/humble/setup.bash
if [[ -f /home/changes/Research/perception_ws/install/setup.bash ]]; then
  source /home/changes/Research/perception_ws/install/setup.bash
fi
source "$root/runtime_ros/install/setup.bash"

export ROS_LOCALHOST_ONLY=1
view_port=${GAZEBO_MASTER_URI##*:}
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p "$root/runtime_ros/log"
log_dir=$(mktemp -d "$root/runtime_ros/log/scene_view_${scene}_XXXXXX")
export ROS_LOG_DIR="$log_dir/ros"
export GAZEBO_LOG_PATH="$log_dir/gazebo"
visual_args=(use_sim_time:=true odom_topic:=/ground_truth/odom goal_frame:=world)

args=(stage1_root:="$mpc_root" gui:=true dry_run:=false shadow_mode:=false
      trace_path:="$log_dir/controller.jsonl")
if [[ -n "${SA_VIEW_SPEED_LIMIT:-}" ]]; then args+=(speed_limit:="$SA_VIEW_SPEED_LIMIT"); fi
case "$scene" in
  scene1_static)
    launch=wall_smoke.launch.py
    args+=(world:="$root/sa_srm_mpc_gazebo/worlds/scene1.world"
           spawn_x:=0.0 spawn_y:=0.0 spawn_yaw:=0.0 goal_x:=2.0 goal_y:=0.0)
    visual_args+=(goal_x:=2.0 goal_y:=0.0)
    ;;
  demo_rectangular)
    launch=wall_smoke.launch.py
    visual_args+=(show_static_map:=false goal_x:=-1.0 goal_y:=-1.0)
    ;;
  *) launch=wall_dynamic.launch.py; args+=(scenario:="$scene")
     visual_args+=(goal_x:=0.0 goal_y:=4.0) ;;
esac

children=()
cleanup() {
  trap - EXIT INT TERM
  # Each ROS launch forwards SIGINT to its children.  Signalling the whole
  # group here as well would interrupt Gazebo and other nodes twice.
  for pid in "${children[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
  for (( i=0; i<150; i++ )); do
    alive=0
    for pid in "${children[@]}"; do
      if kill -0 -- "-$pid" 2>/dev/null; then alive=1; fi
    done
    if (( alive == 0 )); then break; fi
    sleep 0.1
  done
  for pid in "${children[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  sleep 0.5
  for pid in "${children[@]}"; do
    if kill -0 -- "-$pid" 2>/dev/null; then kill -KILL -- "-$pid" 2>/dev/null || true; fi
  done
  for pid in "${children[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

echo "场景：$scene；Gazebo + RViz；小车运动已启用。"
echo "ROS 域：$ROS_DOMAIN_ID；Gazebo 端口：$view_port；日志：$log_dir"
echo "MPC 配置根目录：$mpc_root；速度上限：${SA_VIEW_SPEED_LIMIT:-场景默认值}"
echo 'RViz 显示 3D 静态地图、淡蓝地面、已行驶轨迹及纯雷达感知圆柱/速度/预测/墙段。'
echo '小车默认在到达目标后停车；Ctrl+C 或关闭 RViz 结束本轮。'
setsid env --default-signal=INT ros2 launch sa_srm_mpc_gazebo "$launch" "${args[@]}" >"$log_dir/gazebo_launch.log" 2>&1 &
children+=("$!")
setsid env --default-signal=INT ros2 launch sa_srm_mpc_gazebo lidar_visualization.launch.py "${visual_args[@]}" >"$log_dir/rviz.log" 2>&1 &
children+=("$!")
# Closing RViz ends the visualization launch and this viewer's process groups.
wait -n "${children[@]}"
