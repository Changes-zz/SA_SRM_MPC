#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
experiment_dir=$PWD
if (( $# > 1 )) || [[ ${1:-} != '' && ${1:-} != --run-missing ]]; then
    printf 'Usage: %s [--run-missing]\n' "$0" >&2
    exit 2
fi
export PYTHONDONTWRITEBYTECODE=1
export MPLCONFIGDIR
MPLCONFIGDIR=$(mktemp -d "$experiment_dir/.matplotlib-XXXXXX")
trap 'rm -r -- "$MPLCONFIGDIR"' EXIT

python3 prepare_experiment.py
if [[ ${1:-} == --run-missing ]]; then
    source /opt/ros/humble/setup.bash
    source "$experiment_dir/../../../perception_ws/install/setup.bash"
    source "$experiment_dir/../../runtime_ros/install/setup.bash"
    export DISPLAY=${DISPLAY:-:1}
fi

runs=(T2.0_N20 T2.5_N25 T3.0_N30 T3.5_N35 T4.0_N40 T5.0_N50 T7.0_N70 T9.0_N90
      opt_dt02_T4.0_N20 opt_dt02_T5.0_N25 opt_multiseed_T2.0_N20)
for run in "${runs[@]}"; do
    if [[ ! -d "runs/$run" ]]; then
        if [[ ${1:-} != --run-missing ]]; then
            printf 'Missing %s. Run with --run-missing on the ROS desktop.\n' "$run" >&2
            exit 1
        fi
        profile=()
        if [[ $run == opt_* ]]; then profile=(--optimization "$run"); fi
        python3 run_horizon_trial.py --steps "${run##*N}" --output "runs/$run" "${profile[@]}"
    fi
    if [[ ! -s "runs/$run/crossing/cost_verification.json" ]]; then
        python3 check_costs.py "runs/$run/crossing"
    fi
done

python3 aggregate_sweep.py
python3 aggregate_sweep.py --optimization
python3 plot_results.py
python3 package_videos.py
python3 verify.py
