# Reproduce Drone Clearance SLAM

Start with the [project overview](README.md) for the recorded flight, measured results and architecture. Commands run from the repository root unless a block changes directories.

For the offline research experiments, start with [adaptive loop activation](results/slam/activation/), [loop density and weighting](results/slam/density/), [LiDAR motion compensation](results/slam/deskew/), [cross-dataset trajectory replay](results/slam/cross/), [global LiDAR retrieval](docs/place-recognition.md#reproduce), [temporal loop verification](docs/temporal-replay.md), [geometric loop verification](docs/geometric-verification.md#reproduce), [held-out yaw calibration](docs/yaw-replay.md), the [four-dataset robustness study](docs/robust-replay.md), [frozen loop comparisons](docs/solver-study.md#reproduce), [single-loop faults](docs/loop-stress.md#reproduce) or [the evo timing benchmark](docs/upstream/README.md#reproduce).

## Weeks 1–2 · Warehouse reference flight

A quadrotor travels to an inspection waypoint and returns. Two routes share the same start, goal and altitude. The scorer and Gazebo world generator share the same rack and wall dimensions. All coordinates use Gazebo ENU in metres.

### Run the geometry benchmark

From the repository root, with Node.js 18 or later:

```sh
node sim/test.cjs
node sim/cli.cjs reference short
node sim/cli.cjs reference wide
```

The racks leave a 1.20 m opening. A spherical 0.40 m envelope centered on the X500 base_link leaves 0.20 m on either side when centered. A 0.20 m lateral shift reaches contact. The wide route passes between the north rack and north wall. At 1.50 m altitude, the floor limits its nominal clearance to 1.10 m. Round-trip lengths are 20.0 m and 35.2 m. For the tested X500 model, base_link sits 0.24 m above the model origin. The runner rotates this offset into world ENU using the model attitude. The maximum swept rotor-mesh vertex radius about base_link is 0.3961 m rounded up, including rotor placement, STL scale and visual offset. The score measures separation of the enclosing sphere.

The scorer returns a signed clearance interval for a piecewise-linear trajectory. Positive values indicate separation. At the default 2 cm sampling step, the interval width is 1 cm. For recorded flights this bound applies to linear interpolation of logged positions. Missing Gazebo samples or motion between samples can introduce additional error.

### Run a simulator trial

Integration target: Linux, Gazebo Harmonic with Python bindings for gz-transport13 and gz-msgs10, a Gazebo-capable PX4 SITL source checkout with its model submodule initialized, Python 3 with `mavsdk==3.17.4`, and Node.js. Generate the world from the checkout's own default world to retain its PX4 sensor systems, physics, gravity and ground plane. Use standard real-time simulation speed.

```sh
# Terminal 1, repository root. Set PX4_DIR to your PX4-Autopilot source checkout.
mkdir -p build/worlds
node sim/cli.cjs world "$PX4_DIR/Tools/simulation/gz/worlds/default.sdf" > build/worlds/warehouse.sdf
export GZ_SIM_RESOURCE_PATH="$PX4_DIR/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH:-}"
gz sim -s -r build/worlds/warehouse.sdf
```

```sh
# Terminal 2. Use a fresh working directory for each trial.
build="$PX4_DIR/build/px4_sitl_default"
cd "$(mktemp -d)"
PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 PX4_GZ_WORLD=warehouse "$build/bin/px4" -d "$build/etc"
```

```sh
# Terminal 3, repository root, with Gazebo bindings and mavsdk importable.
python3 sim/fly.py short short-truth.json
node sim/accept.cjs short short-truth.json
```

Restart SITL at the same spawn and repeat with `wide wide-truth.json`. The runner uses the Gazebo vehicle model pose as feedback and sends PX4 bounded NED velocity setpoints. Takeoff and landing are excluded from the inspection trace. If the process exits with an error, retain the trace for debugging and mark the trial incomplete. Choose a new output filename on retry. If the spawned model is named differently, pass its exact name via `--model`.

### Acceptance

Both closed-loop reference flights completed and landed on 2026-12-04. One accepted trial per route is included.

| Route | Reference length | Flown length | Reference clearance | Minimum clearance interval | Nearest obstacle |
|---|---:|---:|---:|---:|---|
| Short | 20.00 m | 20.21 m | 0.20 m | 0.114–0.124 m | South rack |
| Wide | 35.20 m | 36.68 m | 1.10 m | 0.695–0.705 m | North rack |

The short flight came 7.6 cm south of the aisle center at its closest point. On the wide flight the body center reached y = 3.305 m alongside the north rack versus a planned 3.800 m. This lateral tracking error made the rack the limiting obstacle. An earlier short trial rose above shelf height. The final controller regulates vertical speed independently of horizontal waypoint distance and settles at inspection altitude before recording.

1. Geometry tests pass, including centered, offset, tangent, penetrating and between-waypoint cases.
2. Both PX4 trials complete the outbound and return legs and land. Save each truth trace and its clearance report alongside the exact PX4 revision and simulator version.
3. Compare the scored trajectories with their reference intervals. Investigate the closest obstacle and location for any lost clearance. A flight's measured minimum depends on tracking error.

The acceptance checker verifies start and return within 8 cm, waypoint order, positive lower clearance bound, and passage through the intended aisle with the whole proxy below rack height. The JSON reports also include takeoff and landing transitions from the PX4 ULog. Score either archived inspection trace with:

```sh
node sim/accept.cjs short results/warehouse/short-truth.json
node sim/accept.cjs wide results/warehouse/wide-truth.json
```

Tests used Ubuntu 24.04.4, Gazebo Sim 8.11.0, Python 3.12.3, MAVSDK 3.17.4 and Node 20.20.2. The existing PX4 SITL build came from a locally modified checkout at `85df8c2281c2466b30a121b22b0bf33dc69bcfe4` (executable SHA-256 `a5fff9ba081b70bd7f9fab01907497eb016eb47178d23239ac900a51dca0150c`). Gazebo model revision: `d754381a1cecdd7f17050acd72bf5bf1327bced6`.

[PX4 Gazebo simulation and custom worlds](https://docs.px4.io/main/en/sim_gazebo_gz/index)

## Weeks 3–4 · LiDAR–inertial odometry

The FAST-LIO2 ROS 2 port consumes LiDAR scans and IMU measurements and publishes `camera_init → body` on `/Odometry`. The warehouse runner can follow its waypoints from this estimate while recording Gazebo poses for evaluation. PX4 SITL still provides low-level tracking of NED velocity setpoints.

### Build and replay NTU VIRAL

The tested stack uses Ubuntu 24.04, ROS 2 Jazzy, the Jazzy PCL and Gazebo bridge packages, and the FAST-LIO2 revision pinned by the setup script. The script needs `colcon`, `git`, `curl`, a C++ compiler and Python development headers.

```sh
source /opt/ros/jazzy/setup.bash
bash odometry/build_fast_lio.sh ~/fast-lio-jazzy
source ~/fast-lio-jazzy/install/setup.bash
export ROS_DOMAIN_ID=81 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

python3 -m venv --system-site-packages ~/clearance-eval-venv
source ~/clearance-eval-venv/bin/activate
python -m pip install 'rosbags==0.11.11' scipy

# Download and extract eee_03.zip from the dataset site linked below.
rosbags-convert --src eee_03/eee_03.bag --dst eee_03_sensors \
  --dst-storage mcap --dst-typestore ros2_jazzy \
  --include-topic /os1_cloud_node1/points /imu/imu
bash odometry/replay.sh eee_03_sensors replay_eee_03
python odometry/evaluate.py eee_03/eee_03.bag replay_eee_03/odom --save-estimate estimate.csv
```

Replay preserves the original sensor header timestamps. The dataset calibration maps the horizontal Ouster origin to the body IMU with translation `[-0.050, 0, 0.055]` m and identity rotation. The Ouster point field `t` is a uint32 offset in nanoseconds. The evaluator checks timestamp ordering and scan coverage by IMU. It rotates the calibrated body-to-prism lever arm by the estimated orientation, interpolates onto Leica sample times with an odometry gap limit of 250 ms, and applies one rigid SE(3) alignment with unit scale. The reported one-second displacement error uses intervals with continuous reference coverage. [NTU VIRAL dataset](https://ntu-aris.github.io/ntu_viral_dataset/) · [Leica evaluation protocol](https://ntu-aris.github.io/ntu_viral_dataset/evaluation_tutorial.html)

Two 1× replays of `eee_03` produced these results.

| Replay | Odometry poses | Matched Leica positions | Aligned position RMSE | Position error p95 | 1 s displacement RMSE |
|---|---:|---:|---:|---:|---:|
| [1](results/odometry/eee_03.json) | 1,606 | 2,779 | 0.117 m | 0.184 m | 0.070 m |
| [2](results/odometry/eee_03-repeat.json) | 1,685 | 2,896 | 0.120 m | 0.183 m | 0.073 m |

The zip SHA-256 is `c842b269cbc9c31788b22095d49e49814499769ef22df9a0728c9e7f2a0f8b94`. The input contains 1,814 LiDAR scans and 70,475 IMU measurements. Point offsets span a median of 99.9 ms, and 1,813 scan ends fall within the IMU time span. The replays varied in output coverage. The longest odometry gaps were 688 ms and 621 ms. These coverage figures accompany the error metrics because the evaluator skips interpolation across gaps over 250 ms. [First estimated trajectory](results/odometry/eee_03.csv)

### Run the warehouse with odometry feedback

Set `PX4_DIR` to the checkout with the X500 SITL build above. Use a dedicated ROS domain and select a Python environment with `mavsdk==3.17.4`, Gazebo Harmonic bindings and Jazzy `rclpy`. Run one SITL trial at a time on the default MAVLink port.

```sh
export ROS_DOMAIN_ID=83
export PX4_DIR=~/PX4-Autopilot
export SIM_PYTHON=~/clearance-sim-venv/bin/python
bash odometry/simulate.sh short warehouse_lio_short
```

The launcher creates an isolated X500 model with a 32-ring GPU LiDAR at 10 Hz and reuses the base-link IMU at 250 Hz. Gazebo timestamps each scan snapshot at acquisition. The bridge encodes its rays at the end of a nominal 100 ms scan window so FAST-LIO associates them with that instant. The initial level, east-facing spawn fixes the odometry axes, and the skid height supplies the 0.227 m vertical origin offset. During flight, the outer position loop consumes FAST-LIO and aborts on stale estimates. The trial saves the truth trace and applies the same geometric and waypoint checks as the reference run.

Set `LIO_FEEDBACK=lio-floor` to try the flat-floor constraint. It uses recent downward LiDAR returns and the estimated attitude to infer height above the floor. Horizontal feedback still comes from FAST-LIO. This mode assumes a level floor and falls back to the FAST-LIO altitude when the return cluster lacks support.

### Closed-loop results

The warehouse scorer uses the same 40 cm body envelope and 8 cm waypoint tolerance as the reference trials. PX4 logs confirm takeoff and landing on both FAST-LIO trials. The estimates guided each flight through its aisle and back, while the Gazebo trace exposed waypoint errors that the onboard estimate did not show.

| Trial | Minimum clearance interval | Distance to inspection point | Return error | Acceptance |
|---|---:|---:|---:|---|
| [Short, FAST-LIO](results/odometry/warehouse-short-report.json) | 0.144–0.154 m | 0.109 m | 0.016 m | Missed waypoint |
| [Wide, FAST-LIO](results/odometry/warehouse-wide-report.json) | 1.081–1.091 m | 0.186 m | 0.010 m | Missed waypoints |
| [Short, FAST-LIO with floor height](results/odometry/warehouse-short-floor-report.json) | 0.150–0.160 m | 0.064 m | 0.017 m | Passed |

The accepted run used 751 floor height updates, passed all three waypoint checks and flew 20.18 m during the inspection leg. Floor aiding was verified on the short route. The clearance interval describes the 40 cm body proxy along the recorded trace.

```sh
LIO_FEEDBACK=lio-floor bash odometry/simulate.sh short warehouse_lio_short_floor
node sim/accept.cjs short results/odometry/warehouse-short-floor-truth.json
```

## Weeks 5–6 · Occupancy, ESDF and fixed-margin planning

The warehouse runner can build its map and replan from live LiDAR and odometry. The selected mission supplies inspection waypoints, including the turns on the wide route. A* computes the path between successive goals from the current sensor map. Gazebo geometry and vehicle poses are used to score the executed trace.

1. Match each selected LiDAR scan to FAST-LIO odometry and transform its returns into the local ENU frame. Begin the planning map after the reference takeoff and hover.
2. Carve rays into a bounded 15 cm voxel grid. Each voxel holds saturated free or occupied evidence. An unobserved voxel starts unknown. The ESDF stores distance to occupied voxel centers in metres, with negative values in occupied cells.
3. Search six-connected 3D cells in the inspection altitude band. Use a verified partial path when the full goal lies beyond the reachable map. Shortcut the path to a local target within 1 m. Each segment tests sampled center positions against the free mask and uses the ESDF and occupied voxel boxes to enforce a 44 cm center-to-obstacle distance. This consists of the 40 cm body proxy and a 4 cm fixed margin.
4. Send bounded velocity commands to PX4 with altitude feedback. The planner replans as new map data arrive, holds position if a checked segment is unavailable and ends the leg on timeout. The flight runner records the Gazebo truth trace independently.

The free-space test covers sampled center positions. Unobserved cells inside the body envelope, tracking error, pose drift and vehicle braking remain limitations of this fixed-margin baseline. The scorer checks actual clearance against the simulated obstacles after the flight.

```sh
# Use the ROS 2 and SITL environment from Weeks 3–4, with SciPy importable.
python3 -m unittest planning.test_voxel -v
ONLINE_PLAN=1 LIO_FEEDBACK=lio-floor bash odometry/simulate.sh wide warehouse_planned_wide
```

The trial writes `plan.jsonl` with paths, map versions, timing and the first NED velocity setpoint issued on each replan. `voxel-map.npz` contains `origin`, `resolution`, `evidence` and `esdf`. Negative evidence is free, evidence of at least 2 is occupied, and the remaining values are unknown. `truth.json` records the actual inspection leg and `acceptance.json` checks waypoint order, the chosen aisle, return error and the fixed margin.

### SITL acceptance

The wide-route trial reached all seven waypoints, flew 41.42 m during the inspection leg, returned within 6.3 cm and landed. Its measured minimum clearance was 39.7–40.7 cm. The closest obstacle was the floor during a low-altitude hold on the return leg. The log contains 272 decisions, including 178 A* searches and 46 holds. Replanning time, including ESDF refresh when needed, was 47 ms at p50 and 271 ms at p95. [Wide-route report and artifacts](results/planning/)

An earlier short-route build held near the entrance and landed after the planner failed to find a usable segment. Its saved map shows occupied voxels intruding into the aisle entrance, including voxels absent from the geometric reference. The wide-route trial used a fresh map after takeoff and a narrower search altitude band. [Short-route development report](results/planning/short-development-report.json)

```sh
gzip -dc results/planning/wide-truth.json.gz | node sim/accept.cjs wide /dev/stdin 0.04
```

## Weeks 7–9 · Body-aware clearance and calibrated margins

The X500 envelope uses nine spheres around the base, landing gear and four rotor disks. The rotor radii cover the scaled propeller mesh about each motor axis, including the visual offset. The clearance query rotates the sphere centers with the estimated body pose and checks them along the candidate segment. It interpolates rotation with SLERP and subtracts a bound on between-sample motion. This detects intermediate contacts even when the endpoint poses are clear.

The calibrated policy estimates the upper tail of clearance overestimation. It fits a 95th-percentile margin using candidates whose original prediction meets the 4 cm threshold. Returns from the nearest obstacle neighborhood supply a density feature through the number of occupied voxels within 30 cm. In the online planner the nearest voxel's last LiDAR hit supplies surface age. Groups with insufficient calibration data use the pooled estimate. The planner tries shorter segments when the full lookahead fails and holds if none pass. The online free-space gate checks the vehicle center. The planner logs the fraction of sampled body sphere centers observed free.

### Held-out policy comparison

The benchmark uses analytical warehouse layouts with thin lips, occasional blocked detours, sparse surface returns, stale geometry and registration perturbations. Each policy sees the same candidate paths and observations. A separate box model scores selected paths under a shared lateral tracking perturbation. Calibration uses 96 layouts, fixed-margin selection uses 56, and the final comparison uses 512 missions over 128 disjoint layouts. These experiments test route selection under controlled map errors. PX4 flight dynamics are evaluated in SITL.

| Policy | Completed | Clearance violations | Eligible prediction coverage |
|---|---:|---:|---:|
| Body envelope with fixed 5 cm margin | 303/512 | 4/512 | — |
| Density and age | 303/512 | 4/512 | 96.0% |
| Density only | 303/512 | 4/512 | 95.7% |
| Age only | 306/512 | 8/512 | 94.2% |
| Pooled quantile | 306/512 | 10/512 | 93.9% |

The 5 cm baseline was selected on the tuning split at the same completion rate as the calibrated policy. The held-out benchmark shows equal completion and violation counts for the two policies. Adding age to density changed prediction coverage and left mission-level outcomes unchanged in this experiment. [Benchmark and split seeds](results/clearance/benchmark.json) · [Calibration parameters](results/clearance/calibration.json)

![Held-out mission completion and clearance violations](results/clearance/tradeoff.png)

The archived narrow-aisle hold was replayed as a 70 cm forward candidate using the final saved map. The fixed sphere estimated **−30.1 cm**, the nine-sphere model estimated **−20.4 cm**, and the independent warehouse geometry gave **+12.0 cm** for the nine-sphere model at the same nominal poses. The occupied voxels at the entrance remain a mapping failure case. [Entrance audit](results/clearance/entrance-audit.json)

```sh
python3 -m unittest planning.test_clearance planning.test_voxel -v
OPENBLAS_NUM_THREADS=1 python3 -m planning.benchmark /tmp/warehouse-clearance-benchmark
python3 -m planning.plot_tradeoff /tmp/warehouse-clearance-benchmark/benchmark.json /tmp/warehouse-clearance-tradeoff.png
python3 -m planning.score_body audit-entrance results/clearance/calibration.json
```

To enable the experimental clearance gate in the existing SITL environment, pass the benchmark calibration artifact to the launcher. The trial records the Gazebo attitude trace in `truth-pose.json` and the computed margin and measurement context in `plan.jsonl`.

```sh
CLEARANCE_CALIBRATION=results/clearance/calibration.json ONLINE_PLAN=1 LIO_FEEDBACK=lio-floor \
  bash odometry/simulate.sh wide warehouse_adaptive
python3 -m planning.score_body trace warehouse_adaptive/truth-pose.json
```

### SITL verification

The calibrated planner completed all seven waypoints on the wide route and landed. The inspection legs covered 39.38 m. The independent nine-sphere scorer measured a minimum of 1.035–1.040 m between the logged poses. Of 280 accepted body checks, 184 applied a 0 cm correction, 22 applied 5.24 cm and 74 applied 6.13 cm. Replanning with map refresh and the body check took 68 ms at p95 on the test machine.

Some accepted segments included body sphere centers without free-space observations. The oldest limiting surface used by the planner was 50.3 s old, beyond the 0.85 s stale condition generated by the benchmark. The wider age range is represented by the same stale bin. The single SITL trial verifies integration and waypoint tracking. Performance comparisons come from the paired benchmark. [Flight report](results/clearance/wide-flight-report.json) · [Recorded pose and attitude trace](results/clearance/wide-truth-pose.json.gz) · [Planner decisions](results/clearance/wide-plans.jsonl.gz)

```sh
python3 -m planning.score_body trace results/clearance/wide-truth-pose.json.gz
```

## Weeks 10–12 · Loop closure and runtime profile

The graph uses LiDAR scans in a gravity-aligned local frame. It retrieves candidates with polar scan descriptors, checks point-to-plane registration, overlap and observability, then requires a second consistent revisit. A sparse 4-DoF optimizer anchors the first pose and applies a Cauchy loss to loop edges. Since the graph worker only publishes the map correction, its results can move the global map while PX4 keeps tracking in the local frame. [Scan Context](https://gisbi-kim.github.io/publications/gkim-2018-iros.pdf) · [ROS REP-105](https://www.ros.org/reps/rep-0105.html)

### Software checks and archived evidence

Ubuntu 24.04 and Python 3.12 were used for the checked-in results. Python packages for the software checks are NumPy, SciPy and MAVSDK. The reports and renderer additionally use PyULog, Matplotlib and FFmpeg.

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install 'numpy==1.26.4' 'scipy==1.11.4' 'mavsdk==3.17.4'
OPENBLAS_NUM_THREADS=1 python -m unittest planning.test_voxel planning.test_clearance slam.test_slam slam.test_control -v
node sim/test.cjs
python -m portfolio.verify
```

### Replay the real LiDAR with the accepted FAST-LIO2 estimate

Use the NTU VIRAL download, sensor conversion and Python environment from Weeks 3–4. The archived FAST-LIO2 result is used for both tests. Each Ouster point is transformed using interpolated odometry at its acquisition time. The graph has no access to Leica poses. The evaluator uses Leica only to score the output.

```sh
OPENBLAS_NUM_THREADS=1 python -m slam.replay eee_03/eee_03.bag eee_03_sensors \
  results/odometry/eee_03.csv replay_phase5
OPENBLAS_NUM_THREADS=1 python -m slam.replay eee_03/eee_03.bag eee_03_sensors \
  results/odometry/eee_03.csv replay_phase5_drift --inject-drift 0.50 0.25 0.05 0.02
```

The optional stress case adds a linearly increasing odometry error with the given XYZ endpoint in metres and yaw endpoint in radians. Both runs retain the original acquisition times and use the same pose evaluation protocol as Weeks 3–4. [Replay evidence](results/slam/replay-profile.json)

### Run PX4 with live loop closure

Source the ROS 2 and FAST-LIO overlays, point `PX4_DIR` at the existing SITL build and choose the same Python environment as in Weeks 3–4. Run the two trials sequentially, using distinct ROS domains. Leave `OPENBLAS_NUM_THREADS=1` for comparable worker behavior.

```sh
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export OPENBLAS_NUM_THREADS=1 ONLINE_PLAN=1 LOOP_CLOSURE=1 LIO_FEEDBACK=lio-floor
export CLEARANCE_CALIBRATION=results/clearance/calibration.json
ROS_DOMAIN_ID=88 bash odometry/simulate.sh wide phase5_nominal
ROS_DOMAIN_ID=90 PROFILE_CPU_WORKERS=4 bash odometry/simulate.sh wide phase5_load
python -m slam.assess phase5_nominal phase5_load results_local/slam
```

Run `ros2 run tf2_ros tf2_echo clearance_map clearance_odom` in the active trial's ROS domain to see the global correction. `clearance_odom → clearance_body` carries the local feedback pose. `loop-report.json` logs each candidate, verification outcome and correction. `pose-graph.npz` stores the raw and optimized keyframes, levelled point clouds and offsets. `plan.jsonl` logs the mapping and control timing boundaries, transform revisions and any odometry watchdog events. `cpu-load.jsonl` confirms work elapsed and CPU seconds for the competing load.

### Render the portfolio assets

Install Matplotlib into the evaluation environment and put FFmpeg on PATH. The renderer uses the checked-in pose, map and planner logs.

```sh
python -m portfolio.render results/slam media
python -m portfolio.plots results/slam media
```

### What the checks measure

- A revisit must be at least 6.5 m of travelled distance and 12 s apart. The odometry prior limits the candidate neighborhood to 1.25 m. This keeps the online search bounded and limits recall once drift pushes a true revisit outside that neighborhood.
- A candidate passes ICP when overlap is at least 55%, inlier point-to-point RMSE is at most 13 cm and the gravity-aligned geometry passes the information check. Distinct transforms with similar scores are rejected. A second compatible revisit confirms the factor.
- The latency clock starts when the ROS point-cloud subscription receives the scan used for the map. The end is the velocity command dispatch call. It includes time spent reusing a map across replans. Scan age in simulation time, the planner's computation time, occupancy integration and MAVSDK RPC duration are logged separately.
- The simulator acceptance uses a 4 cm clearance threshold over the recorded inspection leg, an 8 cm waypoint tolerance and a PX4 landing transition. The nine-sphere score and the original conservative sphere check are both preserved. Each load profile represents one accepted flight on the stated machine.
