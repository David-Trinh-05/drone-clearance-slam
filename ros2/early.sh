#!/usr/bin/env bash
# Source ROS 2 Jazzy and the clearance_slam overlay before running.
set -eo pipefail
if [ "$#" -ne 2 ]; then
    echo 'Usage: bash ros2/early.sh SWEEPS_NPZ NEW_RESULTS_DIR' >&2
    exit 2
fi
sweeps=$(realpath "$1")
out=$(realpath -m "$2")
test -f "$sweeps"
mkdir -p "$(dirname "$out")"
mkdir "$out"
cd "$(dirname "$0")/.."
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for mode in fixed adaptive strict past; do
    python3 -m slam.ros_sweeps "$sweeps" "$out/$mode.csv" --workers 4 --rate 1 \
        --timeline "$out/$mode-clock.csv" --verification "$mode" --estimates "$out/$mode-recorded.csv"
    python3 -m slam.ros_sweeps "$sweeps" "$out/$mode-z.csv" --workers 4 --case vertical \
        --verification "$mode" --estimates "$out/$mode-vertical.csv"
done
python3 -m slam.early_report "$out" --source "$out"
