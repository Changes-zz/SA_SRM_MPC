#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
experiment_dir=$PWD
source /opt/ros/humble/setup.bash
source /home/changes/perception_ws/install/setup.bash
source "$experiment_dir/../../runtime_ros/install/setup.bash"
set -u
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export MPLCONFIGDIR=/tmp/sa64_nonuniform_mpl
if [[ ${1:-} == --run-new && $# == 2 ]]; then
    new_output=$2
    python3 - "$new_output" <<'PY'
from pathlib import Path
import sys
p=Path(sys.argv[1])
assert p.is_absolute(),'Use an absolute output path'
assert not p.exists() or not any(p.iterdir()),'Output must be new or empty'
PY
    python3 test_gates.py
    python3 test_regression.py
    python3 run_suite.py --output "$new_output"
    printf 'All raw trial attempts retained in %s\n' "$new_output"
    exit 0
elif (( $# != 0 )); then
    printf 'Usage: %s [--run-new /absolute/new/output]\n' "$0" >&2
    exit 2
fi
python3 prepare.py
python3 summarize.py
python3 validation_metrics.py
python3 audit_costs.py
python3 verify.py
python3 make_diff.py
python3 plot_results.py
