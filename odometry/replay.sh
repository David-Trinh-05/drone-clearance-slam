#!/usr/bin/env bash
# Source ROS and the FAST-LIO overlay first. Use an unused ROS_DOMAIN_ID.
set -eu
bag=$(realpath "${1:?supply a converted sensor bag}")
output=${2:?supply a new output directory}
config=$(realpath "$(dirname "$0")/ntu_viral.yaml")
mkdir "$output"
cd "$output"
mapper="$(ros2 pkg prefix fast_lio)/lib/fast_lio/fastlio_mapping"
"$mapper" --ros-args --params-file "$config" >mapping.log 2>&1 &
mapper_pid=$!
rec_pid=
cleanup() {
    if [[ -n "$rec_pid" ]]; then kill -TERM "$rec_pid" 2>/dev/null || true; wait "$rec_pid" || true; fi
    kill -TERM "$mapper_pid" 2>/dev/null || true
    wait "$mapper_pid" || true
}
trap cleanup EXIT
ros2 bag record -o odom -s mcap --topics /Odometry >record.log 2>&1 &
rec_pid=$!
for attempt in {1..30}; do
    if grep -q 'Subscribed to topic.*Odometry' record.log; then break; fi
    kill -0 "$mapper_pid" && kill -0 "$rec_pid" || exit 1
    sleep 1
done
grep -q 'Subscribed to topic.*Odometry' record.log
ros2 bag play "$bag" --disable-keyboard-controls --rate "${REPLAY_RATE:-1}" >play.log 2>&1
sleep 2
kill -0 "$mapper_pid"
