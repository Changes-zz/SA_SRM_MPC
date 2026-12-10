#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
experiment_dir=$PWD
source /opt/ros/humble/setup.bash
source /home/changes/perception_ws/install/setup.bash
source "$experiment_dir/../../runtime_ros/install/setup.bash"
set -u
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export MPLCONFIGDIR=/tmp/sa65_stage4_mpl
if [[ ${1:-} == --run-new && $# == 2 ]]; then
    new_output=$2
    python3 - "$new_output" <<'PY'
from pathlib import Path
import sys
p=Path(sys.argv[1]);assert p.is_absolute(),'Use absolute path'
assert not p.exists() or not any(p.iterdir()),'Output must be new or empty'
p.mkdir(parents=True,exist_ok=True)
PY
    python3 prepare.py
    python3 test_gates.py > "$new_output/gates.log" 2>&1
    python3 test_regression.py > "$new_output/pytest.log" 2>&1
    python3 run_suite.py --output "$new_output"
    printf 'New raw 16-trial matrix retained in %s\n' "$new_output"
    exit 0
elif (( $# != 0 )); then
    printf 'Usage: %s [--run-new /absolute/new/output]\n' "$0" >&2
    exit 2
fi
python3 prepare.py
python3 summarize.py
python3 audit_costs.py
python3 verify.py
python3 make_diff.py
python3 plot_results.py
python3 write_report.py
if [[ -f videos_manifest.json ]]; then
    python3 audit_media_costs.py
    python3 verify_media.py
fi
