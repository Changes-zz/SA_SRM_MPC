#!/usr/bin/env bash
set -eo pipefail
report=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
root=$(cd "$report/../.." && pwd)
cd "$root"
source /opt/ros/humble/setup.bash
source /home/changes/Research/perception_ws/install/setup.bash
source "$root/runtime_ros/install/setup.bash"
python3 "$report/prepare_configs.py"
# Supply a NEW destination; existing recordings are never overwritten.
output=${1:?Usage: bash reproduce.sh NEW_OUTPUT_DIRECTORY}
python3 tools/scene_video/record_rviz_scenes.py crossing mixed dual occlusion \
  --output "$output/formal" --speed-limit .28
for steps in 20 30; do
  cfg="$report/comparison_configs/horizon_$steps"
  python3 tools/scene_video/record_rviz_scenes.py crossing \
    --output "$output/comparison_${steps}" --speed-limit .40 \
    --mpc-root "$cfg" --lidar-config "$cfg/lidar_config.yaml" \
    --prediction-steps "$steps"
done
