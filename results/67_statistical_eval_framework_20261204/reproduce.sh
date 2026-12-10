#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
experiment_dir=$PWD
source /opt/ros/humble/setup.bash
source /home/changes/perception_ws/install/setup.bash
source "$experiment_dir/../../runtime_ros/install/setup.bash"
set -u
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 MPLCONFIGDIR=/tmp/sa67_mpl
if [[ ${1:-} == --run-new && $# == 2 ]]; then
    new_output=$2
    python3 - "$new_output" <<'PY'
from pathlib import Path
import sys
p=Path(sys.argv[1]);assert p.is_absolute()
assert not p.exists() or not any(p.iterdir()),'Use a new empty output directory'
p.mkdir(parents=True,exist_ok=True)
PY
    python3 prepare.py
    python3 test_regression.py > "$new_output/pytest.log" 2>&1
    python3 run_suite.py --output "$new_output"
    python3 collect_results.py --root "$new_output"
elif (( $# == 0 )); then
    python3 prepare.py
    python3 collect_results.py
else
    printf 'Usage: %s [--run-new /absolute/new/output]\n' "$0" >&2
    exit 2
fi
