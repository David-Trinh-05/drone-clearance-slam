#!/usr/bin/env bash
# Start a fresh warehouse flight with FAST-LIO feedback.
set -eu
route=${1:?supply short or wide}
directory=${2:?supply a new output directory}
: "${PX4_DIR:?set PX4_DIR to the PX4 checkout with px4_sitl_default built}"
: "${ROS_DOMAIN_ID:?set a dedicated ROS domain ID}"
project=$(realpath "$(dirname "$0")/..")
px4=$(realpath "$PX4_DIR")
sim_python=${SIM_PYTHON:-python3}
if [[ -n ${CLEARANCE_CALIBRATION:-} ]]; then
    calibration=$(realpath "$CLEARANCE_CALIBRATION")
    [[ ${ONLINE_PLAN:-0} == 1 ]] || { echo "CLEARANCE_CALIBRATION requires ONLINE_PLAN=1" >&2; exit 2; }
fi
if [[ ${LOOP_CLOSURE:-0} == 1 && ${ONLINE_PLAN:-0} != 1 ]]; then
    echo "LOOP_CLOSURE requires ONLINE_PLAN=1" >&2
    exit 2
fi
mkdir "$directory"
cd "$directory"

models="$px4/Tools/simulation/gz/models"
python3 "$project/odometry/warehouse_sensor.py" "$models" "$PWD/models"
node "$project/sim/cli.cjs" world "$px4/Tools/simulation/gz/worlds/default.sdf" >warehouse.sdf
export GZ_PARTITION="clearance_lio_$$"
export GZ_SIM_RESOURCE_PATH="$PWD/models:$models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
pids=()
cleanup() {
    if (("${#pids[@]}")); then
        kill -TERM "${pids[@]}" 2>/dev/null || true
        wait || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if [[ ${PROFILE_CPU_WORKERS:-0} != 0 ]]; then
    python3 "$project/slam/load.py" "$PROFILE_CPU_WORKERS" >cpu-load.jsonl 2>&1 &
    pids+=("$!")
    for attempt in {1..15}; do
        if grep -q '"event": "start"' cpu-load.jsonl; then break; fi
        kill -0 "${pids[0]}"
        sleep 1
    done
    grep -q '"event": "start"' cpu-load.jsonl
fi
gz sim -s -r warehouse.sdf >gazebo.log 2>&1 &
pids+=("$!")
for attempt in {1..30}; do
    if gz topic -l | grep -qx /world/warehouse/clock; then break; fi
    sleep 1
done
gz topic -l | grep -qx /world/warehouse/clock
build="$px4/build/px4_sitl_default"
PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 PX4_GZ_WORLD=warehouse \
    "$build/bin/px4" -d "$build/etc" >px4.log 2>&1 &
px4_pid=$!
pids+=("$px4_pid")
for attempt in {1..60}; do
    if grep -q 'Ready for takeoff' px4.log; then break; fi
    kill -0 "$px4_pid"
    sleep 1
done
grep -q 'Ready for takeoff' px4.log

imu=/world/warehouse/model/x500_0/link/base_link/sensor/imu_sensor/imu
bridge="$(ros2 pkg prefix ros_gz_bridge)/lib/ros_gz_bridge/parameter_bridge"
"$bridge" "$imu@sensor_msgs/msg/Imu[gz.msgs.IMU" --ros-args -r "$imu:=/warehouse/imu" >imu.log 2>&1 &
pids+=("$!")
python3 "$project/odometry/scan_bridge.py" >scan.log 2>&1 &
pids+=("$!")
mapper="$(ros2 pkg prefix fast_lio)/lib/fast_lio/fastlio_mapping"
"$mapper" --ros-args --params-file "$project/odometry/warehouse.yaml" >mapping.log 2>&1 &
pids+=("$!")
# Keep the MAVSDK server lifecycle under this launcher's cleanup.
mavsdk_server=$("$sim_python" -c 'import importlib.util; from pathlib import Path; print(Path(importlib.util.find_spec("mavsdk").origin).parent / "bin/mavsdk_server")')
"$mavsdk_server" -p 50051 --sysid 245 --compid 190 udpin://127.0.0.1:14540 >mavsdk.log 2>&1 &
pids+=("$!")
flight_args=(--mavsdk-server 127.0.0.1)
accept_args=()
if [[ ${ONLINE_PLAN:-0} == 1 ]]; then
    flight_args+=(--plan .)
    if [[ ${LOOP_CLOSURE:-0} == 1 ]]; then flight_args+=(--loop-closure); fi
    if [[ -n ${calibration:-} ]]; then flight_args+=(--clearance-calibration "$calibration"); fi
    accept_args+=(0.04)
fi
"$sim_python" "$project/sim/fly.py" "$route" truth.json --feedback "${LIO_FEEDBACK:-lio}" "${flight_args[@]}"
node "$project/sim/cli.cjs" score truth.json >clearance.json
node "$project/sim/accept.cjs" "$route" truth.json "${accept_args[@]}" >acceptance.json
