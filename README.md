# Drone Clearance SLAM

**LiDAR–inertial navigation for a warehouse inspection drone.** An X500 maps its surroundings, plans in observed 3D space and tracks the mission in PX4. A separate loop-closure backend corrects the global map while local flight control continues in odometry coordinates.

[![Recorded PX4 SITL trajectory over the reconstructed LiDAR map, with live clearance and loop-closure telemetry](media/warehouse-replay.png)](https://raw.githubusercontent.com/David-Trinh-05/drone-clearance-slam/main/media/warehouse-replay.mp4)

[Watch the flight replay (MP4)](https://raw.githubusercontent.com/David-Trinh-05/drone-clearance-slam/main/media/warehouse-replay.mp4) · [6-second animated preview](media/warehouse-preview.gif) · [Reproduce the experiments](REPRODUCE.md) · [Recorded evidence](results/)

The replay is rendered from Gazebo truth, the LiDAR reconstruction and planner decisions recorded during a PX4 SITL flight. The gold path is a planner output and the green path is the flown trajectory. The clearance panel measures the rotor and body envelope against the warehouse geometry.

## Run the ROS 2 package

[Build and launch on Jazzy](ros2/) · [Check the 45 replays](results/ros2/) · [C++ backend](ros2/clearance_slam/src/backend.cpp)

A Python node accepts synchronized LiDAR keyframes and odometry. A C++17 node verifies proposed loops and optimizes the GTSAM graph. Across five flights and nine conditions, all **8,163 proposal decisions** matched the reference experiment. A separate replay reconstructed **205/205 candidate pairs** from SBS 01 point clouds. This package runs independently of the PX4 flight stack below.

**[ROS 2 latency and memory](results/ros2/performance/)** I added incremental iSAM2 updates and parallelized four neighbouring scan registrations. On the local graph service, P95 latency for loop insertions fell from **25.64 to 8.29 ms**. Requests without an insertion rose from **0.58 to 0.96 ms**. [Compare the distributions](media/performance.png) · [Choose a configuration](ros2/#choose-a-solver-and-worker-count)

**[How old is a loop decision?](results/ros2/latency/)** At recorded speed on SBS 01, the verifier waited for two more keyframes before checking each proposal. P95 decision age was **3.22 s** from scheduled query to reply. At 8× playback, up to 85 later frames were already due when a reply arrived. [Compare the three speeds](media/decision-age.png)

**[Early verification](results/ros2/early/)** I tested whether the fourth motion vote could still change the decision. The adaptive policy released 150 of 205 SBS 01 proposals one frame sooner and kept all 205 pairs. On the 195 pairs shared by four policies, P95 fell from **3.22 to 2.26 s**. With injected vertical drift, position RMSE increased by 0.41 mm. [Compare the four policies](media/early-release.png)

## Architecture

```mermaid
flowchart LR
  Sensors[3D LiDAR + IMU] --> LIO[FAST-LIO2]
  LIO --> Grid[Occupancy + ESDF in clearance_odom]
  Grid --> Planner[A* + swept X500 clearance]
  LIO --> Planner
  Planner --> PX4[PX4 Offboard]
  LIO --> Graph[Loop detection + robust 4-DoF pose graph]
  Graph --> TF[clearance_map → clearance_odom]
  PX4 --> Gazebo[Gazebo vehicle]
  Gazebo --> Sensors
  Gazebo --> Score[Independent clearance and waypoint scoring]
```

The local planner consumes LiDAR-derived voxel evidence and odometry. A background worker retrieves place candidates, checks registration geometry and requires temporal confirmation before inserting a loop edge. The global correction travels through a separate TF branch. A control regression test applies a large transform correction and verifies the same target and NED commands. An odometry watchdog commands zero velocity during short gaps and ends the flight if the estimate stays unavailable.

| Component | Implementation |
|---|---|
| Sensor integration | ROS 2 Jazzy, Ouster time-field handling, FAST-LIO2, calibrated LiDAR-to-IMU and Leica lever arms |
| Mapping and planning | 15 cm occupancy, Euclidean distance field, 3D A*, checked path shortcuts and partial paths |
| Clearance | Nine-sphere X500 envelope, quaternion interpolation, empirical margins conditioned on local support and surface age |
| Global SLAM | Polar retrieval, robust point-to-plane ICP, ambiguity and observability gates, sparse xyz+yaw graph |
| Verification | PX4 SITL truth scoring, real-data replay, matched policy benchmark, CPU workload profiling and regression tests |

## Results

[View the reconstructed 3D warehouse and verified loop edges](media/warehouse-map.png)

### Closed-loop PX4 SITL

Both wide-route trials reached all **7 waypoints**, returned within the 8 cm tolerance and landed. CPU workload used four competing workers averaging 4.0 CPU cores on the i7-13700H test machine.

| Metric | Nominal | CPU load |
|---|---:|---:|
| Inspection distance | 37.25 m | 37.73 m |
| Minimum nine-sphere clearance | 0.876–0.882 m | 1.071–1.076 m |
| Verified loop edges inserted | 6 | 6 |
| Global revisions observed while planning | 6 | 5 |
| Replanning p50 / p95 | 48 / 86 ms | 71 / 103 ms |
| Scan reception to setpoint dispatch p95 / p99 | 398 / 1,589 ms | 341 / 380 ms |

Replanning includes a map refresh when needed. Scan reception to dispatch includes waiting on and reusing observations, which accounts for much of the longer tail. These are single-flight measurements per condition. The final loaded loop was exported with the pose graph after the last planning decision. [Flight profile and raw evidence](results/slam/) · [Runtime plot](media/latency.png) · [Observed ROS TF correction](results/slam/tf-observed.json)

### Offline planning on recorded simulation maps

**[From an occupancy grid to a jerk-limited reference](docs/retiming.md)** · A direct crossing intersected a shelf. I connected 3D A* and the swept X500 check to ArcTempo, producing a **12.02 m** detour with a **33.90 s** reference time. A second map yielded only a partial path, so the offline pipeline withheld timing.

[![Checked route on a saved occupancy map and the planned speed through the turn](media/retiming.png)](docs/retiming.md)

### From place recognition to a flight trajectory

**[Can a drone correct height drift sooner?](docs/adaptive.md)** I combined two LiDAR height estimates in a GTSAM pose graph. With 50 cm of synthetic upward drift on a held-out NTU VIRAL flight, the first vertical correction came **29 seconds earlier** and 3D position RMSE fell from **10.51 to 10.18 cm**. A fixed 13 cm threshold gave the same result on that flight. [Compare five flights](media/adaptive.png) · [Reproduce 360 trials](results/slam/adaptive/)

**[Catching a bad height correction with LiDAR](docs/height.md)** I used LiDAR points excluded from ICP to reject two biased loop closures on nya_01. I froze the rule before testing sbs_02, where it rejected four more corrections and restored position RMSE from **12.39 to 7.28 cm**. With 50 cm of injected upward drift on sbs_02, RMSE fell from **13.87 to 9.06 cm** versus horizontal checks alone. [Compare four flights](media/height.png) · [Replay the experiment](results/slam/height/)

**[When two LiDAR loops agree on the wrong altitude](docs/observability.md)** I added full 4×4 loop information to the C++ GTSAM solver and tested an altitude gate on 484 matches. It improved all three synthetic vertical-drift replays, but two insertions on the original nya_01 recording raised RMSE from **7.13 to 10.84 cm**. I replayed each edge separately and kept the extension experimental. [See the comparison](media/observability.png) · [Reproduce the failure](results/slam/observability/)

**[Can a drone correct its position earlier?](docs/bounded.md)** I froze a two-proposal rule on two flights, then tested it inside Nanyang Auditorium. With synthetic drift, the first correction came **89 seconds earlier** and emitted position RMSE fell from **14.56 to 11.98 cm**. A separate limiter held position adjustments to 5 cm per keyframe. The gate missed purely vertical drift. [Compare three flights](media/bounded.png) · [Replay the held-out test](results/slam/bounded/)

**[When should a drone act on a verified loop?](docs/loop-activation.md)** I required three compatible corrections before insertion. On NTU VIRAL eee_02 with synthetic drift, the final trajectory scored **7.55 cm RMSE**. Preserving the positions emitted during replay gave **13.61 cm**. The first correction arrived after 261 seconds. [Compare the timelines](media/loop-activation.png) · [Reproduce the replay](results/slam/activation/)

**[Do closely spaced loops deserve less weight?](docs/loop-density.md)** I compared local weighting with a uniform reduction of the same total weight. On two flights the uniform control edged out the five-second density rule by **1.04 and 0.19 mm** in position RMSE. Keeping fewer loops helped one flight and hurt the other. [Comparison plot](media/loop-density.png) · [Replay 600 conditions](results/slam/density/)

**[Does motion during a LiDAR sweep explain the error?](docs/deskew.md)** I kept 267 pairs and their ICP seeds fixed across two NTU VIRAL flights. Correcting each return to scan end reduced position RMSE from **16.65 to 12.34 cm** on eee_03. FAST-LIO2 alone still scored 11.54 cm. [Compare both flights](media/deskew.png) · [Replay two real scan pairs](results/slam/deskew/)

**[Can a loop closure pipeline calibrated on roads help a drone?](docs/cross-dataset.md)** I tested retrieval, ICP, neighbouring scans and a GTSAM graph together on five recordings. On NTU VIRAL eee_02, 142 of 149 measurable matches were within 8 m. The graph still raised position RMSE from **7.43 to 11.63 cm**. The same constraints helped when I injected drift. [Flight comparison](media/cross-dataset.png) · [Replay the graph](results/slam/cross/)

### Global LiDAR place recognition

**[When should a robot trust its best match?](docs/place-recognition.md)** I implemented a Scan Context variant with circular yaw alignment. On KITTI 08 and 09, it ranked the correct place first on **37/41 revisits**, up from 19 with a radial histogram. The score cutoff also admitted 117 wrong matches. [Inspect the 1,402 queries](results/slam/place/) · [Reproduce](docs/place-recognition.md#reproduce)

[![A false match scores higher than a true reverse revisit on KITTI](media/place-recognition.png)](docs/place-recognition.md)

### Robust loop closure across four datasets

I compared Gaussian, Cauchy, Dynamic Covariance Scaling and switchable constraints on **five recordings** from NTU VIRAL, KITTI, Newer College and TUM RGB-D. On KITTI 06, switchable constraints reduced mean trajectory RMSE from **1.38 m to 0.47 m** versus Gaussian weighting across 32 injected 2 m faults. One bad loop still retained **93%** of its weight.

[Read the failure analysis](docs/robust-transfer.md) · [Explore 4,136 solves](results/slam/robust/) · [C++ switch factor](slam/gtsam/switch_factor.hpp) · [Reproduce](docs/robust-replay.md)

**[Can a yaw noise model learned on one route transfer to another?](docs/yaw-calibration.md)** I froze the model on KITTI 06 and tested it on 05 and 07. On 07, one biased loop retained 98.8% of its weight. I traced the failure to a lower optimization cost for fitting the distorted trajectory (3.18) than for fully disabling that loop (8.00). [Cost audit](results/slam/calibration/failure.csv) · [Replay without raw scans](docs/yaw-replay.md)

**[Can nearby scans catch that biased loop?](docs/geometric-verification.md)** I used disjoint neighbouring scans to check each proposal before graph insertion. The verifier rejected **40/40 injected 2 m shifts** and kept the five original loops on KITTI 05 and 07. A deliberately retrieved lookalike still passed with 150.55 m of relative translation error. [1,152 solves and candidate audit](results/slam/geometry/)

[![Two KITTI 07 loop proposals and the effect of geometric verification on trajectory error](media/geometry-gate.png)](docs/geometric-verification.md)

**[Can four scans distinguish similar intersections?](docs/temporal-verification.md)** The temporal check rejected the known 150 m mismatch. On a new route, KITTI 00, it kept all seven accurate registrations and reduced inaccurate acceptances from **44 to 34** across nearby and forced distant queries. Two distant lookalikes still passed. [Four votes per pair](media/temporal-votes.png) · [3,450 graph solves](results/slam/temporal/) · [Reproduce](docs/temporal-replay.md)

### Real LiDAR replay

**[Can a pose graph absorb a bad loop?](docs/loop-stress.md)** · I biased one accepted measurement at a time in two recorded graphs. A covariance gate rejected 47 of 96 synthetic 2 m faults but missed all 96 at 1 m. The study includes [1,164 solver results](results/slam/stress/) and [regression tests](slam/test_loop_stress.py). The gate remains offline.

**[Trajectory evaluation tooling](docs/upstream/README.md)** · A proposed optimization for evo's path-distance filter preserved every pose pair on six recorded-path configurations. The patch and timing trials are available for review. No upstream PR has been submitted.

**[C++ and GTSAM on two NTU VIRAL flights](docs/solver-study.md)** · I compared a custom 4-DoF factor with Pose3, batch optimization and iSAM2 across 238 configurations. With frozen loop measurements, both recordings showed higher error at zero added drift and lower error at the largest tested drift. [Inspect the solver](slam/gtsam/main.cpp) · [View the comparison](media/solver-study.png)

![ATE comparison for recorded and drift-injected NTU VIRAL odometry](media/ntu-replay.png)

Two loop edges were accepted on each replay of NTU VIRAL `eee_03`. With injected drift, ATE RMSE fell from **20.0 to 14.3 cm**, a **28% reduction**. With the recorded odometry it rose from **11.7 to 14.4 cm**. Both comparisons use the same Leica prism compensation and rigid alignment. [Replay report](results/slam/replay-profile.json) · [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/)

[**Which loop changed the trajectory?**](docs/loop-ablation.md) On recorded odometry, keeping edge 26–78 alone raised RMSE to 16.03 cm. Keeping 32–73 alone gave 12.54 cm. The study tests all four subsets per input and includes error traces and a reproduction command.

### Clearance benchmark and failure analysis

On 512 held-out analytical missions, adaptive and fixed 5 cm margins each reached **303 missions with 4 violations** of the 4 cm clearance threshold. The density-and-age model achieved **96.0%** empirical lower-bound coverage on eligible candidates. [Benchmark](results/clearance/benchmark.json) · [Trade-off plot](results/clearance/tradeoff.png)

At the narrow-aisle regression point, the stored map predicted **−20.4 cm** body clearance for a short segment. The warehouse geometry gave **+12.0 cm** for the same envelope and poses. Occupied voxels near the entrance made the segment infeasible in the map. This failure is preserved as a reproducible audit. [Entrance audit](results/clearance/entrance-audit.json)

## Run the software checks

[![Verify project](https://github.com/David-Trinh-05/drone-clearance-slam/actions/workflows/verify.yml/badge.svg)](https://github.com/David-Trinh-05/drone-clearance-slam/actions/workflows/verify.yml)

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install 'numpy==1.26.4' 'scipy==1.11.4' 'mavsdk==3.17.4'
OPENBLAS_NUM_THREADS=1 python -m unittest planning.test_voxel planning.test_clearance slam.test_slam slam.test_control -v
node sim/test.cjs
python -m portfolio.verify
```

The [reproduction guide](REPRODUCE.md) covers simulator setup, dataset conversion, benchmark seeds and video generation.

## Limitations

- Simulation and replay only. No real drone has flown this stack.
- Closed-loop results come from PX4 SITL, one flight per condition (nominal and CPU load), on the wide warehouse route only.
- The real-data test is a LiDAR replay of NTU VIRAL `eee_03`, not a flight. With the recorded odometry, loop closure made ATE RMSE worse (11.7 → 14.4 cm); it helped only with injected drift.
- On the 512-mission clearance benchmark, adaptive margins did no better than a fixed 5 cm margin (303 missions and 4 violations each).
- At the narrow-aisle entrance the map predicted −20.4 cm clearance where the real geometry gives +12.0 cm, so the planner rejects a feasible segment.
- The virtual rig assumes the documented X500 sensor mounting and a known spawn frame. Unknown space inside the swept envelope and map ageing beyond the calibrated domain are not validated.
