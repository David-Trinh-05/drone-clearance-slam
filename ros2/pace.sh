#!/usr/bin/env bash
# Source Jazzy and the built clearance_slam overlay first.
set -eo pipefail
if [ "$#" -ne 2 ]; then
    echo 'Usage: bash ros2/pace.sh SWEEPS_NPZ NEW_RESULTS_DIR' >&2
    exit 2
fi
sweeps=$(realpath "$1")
out=$(realpath -m "$2")
test -f "$sweeps"
mkdir -p "$(dirname "$out")"
mkdir "$out"
cd "$(dirname "$0")/.."
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
run() {
    python3 -m slam.ros_sweeps "$sweeps" "$out/$1-scans.csv" --workers 4 \
        --rate "$2" --case "$3" --timeline "$out/$1.csv"
    if [ "$3" = recorded ]; then
        cmp results/ros2/sbs_01.csv "$out/$1-scans.csv"
    fi
}
for rate in 1 4 8; do
    run "x$rate" "$rate" recorded
done
run z 1 vertical
python3 -m slam.ros_latency "$out" --source "$out"
