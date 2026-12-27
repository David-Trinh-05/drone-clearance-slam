#!/usr/bin/env bash
# Use a fresh Jazzy shell. Arguments are the sweep archive, two colcon install
# directories and a new output directory, all relative to the caller.
set -eo pipefail
if [ "$#" -ne 4 ]; then
  echo "Usage: bash ros2/benchmark.sh sbs_01.npz P6_INSTALL P7_INSTALL OUT" >&2
  exit 2
fi
sweeps=$(realpath "$1")
old=$(realpath "$2")
new=$(realpath "$3")
out=$(realpath -m "$4")
test "$old" != "$new"
test -f "$sweeps"
test -f "$old/setup.bash"
test -f "$new/setup.bash"
mkdir -p "$(dirname "$out")"
mkdir "$out" "$out/metrics"
cd "$(dirname "$0")/.."
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
scan_pass() (
  source "$2/setup.bash"
  label=$1
  shift 2
  python3 -m slam.ros_sweeps "$sweeps" "$out/$label.csv" --timings "$out/metrics/$label.csv" "$@"
  cmp results/ros2/sbs_01.csv "$out/$label.csv"
)
scan_pass p6 "$old"
scan_pass single "$new" --workers 1
scan_pass parallel "$new" --workers 4
scan_pass parallelb "$new" --workers 4
scan_pass singleb "$new" --workers 1
scan_pass p6b "$old"
source "$new/setup.bash"
for run in batch1 isam21 isam22 batch2 batch3 isam23; do
  python3 -m slam.ros_replay "$out/$run.csv" --solver "${run%?}" --timings "$out/metrics/$run.csv"
done
python3 -m slam.ros_performance "$out/report" --collect "$out"
