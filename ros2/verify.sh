#!/usr/bin/env bash
# Run in a shell with the Jazzy underlay sourced.
set -eo pipefail
cd "$(dirname "$0")/.."
root="$PWD"
ws="${1:-$root/results_local/ros2}"
mkdir -p "$ws"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
cd "$ws"
colcon build --base-paths "$root/ros2" --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --base-paths "$root/ros2" --return-code-on-test-failure --event-handlers console_direct+
colcon test-result --verbose
python3 "$root/ros2/clearance_slam/test/transport.py"
cd "$root"
python3 -m slam.ros_replay results_local/ros2-replay.csv
python3 -m slam.ros_replay results_local/ros2-isam2.csv --solver isam2
python3 -m unittest slam.test_ros_performance slam.test_ros_latency slam.test_early -v
