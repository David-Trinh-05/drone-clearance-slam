# Clearance-aware LiDAR–inertial SLAM for indoor drone inspection

At matched mission completion rates, can a drone reduce clearance violations by adjusting its margin to the quality of its pose and obstacle estimates? Clearance is the minimum separation between the swept vehicle envelope, including rotor tips, and an obstacle. The warehouse has a short aisle and a wide detour to the same inspection waypoint.

**Status.** Weeks 1–2 are complete. The X500 flew both reference routes in PX4 SITL with Gazebo pose feedback. The archived traces establish a geometric scoring baseline. Weeks 3–12 below describe proposed engineering and experiments. [Accepted flight reports and traces](../results/warehouse/)

## System design

```mermaid
flowchart LR
  sensors[LiDAR + IMU] --> timing[Time alignment and scan deskew]
  timing --> lio[LiDAR–inertial odometry]
  lio --> graph[Keyframes and global pose graph]
  lio --> map[Local occupancy and ESDF]
  map --> clearance[Body clearance and calibrated margin]
  lio --> clearance
  graph --> goal[Inspection goal in local frame]
  goal --> plan[Route search and trajectory generation]
  clearance --> plan
  plan --> px4[PX4 trajectory tracking]
  px4 --> sim[Gazebo dynamics]
  sim --> sensors
  sim --> eval[Ground-truth evaluator]
  plan --> eval
```

| Stage | Implementation and interface | Evidence to collect |
|---|---|---|
| Sensor timing | Record LiDAR points, per-point times, IMU and extrinsics with ROS 2. Deskew each scan once in the frontend. | Replay a fixed bag and inject a known clock offset. Check residuals, frame conventions and units. |
| Local odometry | Use FAST-LIO2 to publish continuous odometry, timestamped velocity and registration quality. Preserve directional information about poorly constrained motion. | Report absolute and relative position error on UAV sequences. Check whether quality signals predict error normal to a nearby shelf. [FAST-LIO2](https://github.com/hku-mars/FAST_LIO) |
| Global SLAM | Verify loop candidates by geometric registration, optimize a keyframe pose graph and publish the global correction through `map → odom`. | Measure return drift and false closures between lookalike aisles. Check local setpoint continuity when a loop closes. |
| Local mapping | Raycast deskewed scans into a rolling 3D grid in the odometry frame. Maintain free, occupied and unknown space. Update the Euclidean signed distance field (ESDF) and timestamp each map snapshot. | Compare predicted distances with simulator geometry at corners, occlusions and thin shelf edges. [Voxblox](https://arxiv.org/abs/1611.03631) · [FIESTA](https://arxiv.org/abs/1903.02144) |
| Clearance | Transform body-covering spheres along each candidate trajectory and subtract each radius from its ESDF query. Retain the minimum, its location and the map age. Account for swept motion between queries. | Compare estimates with the independent geometry scorer on the same poses. The initial X500 baseline uses one 0.40 m sphere. |
| Planning and control | Find a 3D route with A*, smooth and time-parameterize it under vehicle limits, then recheck the swept body. Replan at lower speed, choose the detour or execute a verified stopping trajectory when required. | Log the decision, limiting obstacle, map snapshot and scan-to-setpoint latency. Verify that the stopping trajectory fits in observed free space. [FASTER](https://arxiv.org/abs/2001.04420) · [SUPER](https://github.com/hku-mars/SUPER) |

## Research experiment

For each short trajectory segment, compute the signed overestimate `e = predicted minimum clearance − ground-truth minimum clearance`. Positive error measures how much closer the drone could be to a shelf than its map suggests. Evaluate the prediction on matched poses first. Score the executed trace separately to measure the effect of tracking error. In sensor-driven trials, simulator truth is available only to the evaluator.

Fit an upper empirical quantile of this error on calibration layouts. Condition the margin on local point density, map age and pose uncertainty projected onto the nearest surface normal. Subtract the nonnegative margin from predicted clearance before testing the mission threshold. Use a pooled calibration estimate for sparsely observed groups. Measure empirical coverage on held-out warehouses.

Run paired trials on the same layouts and sensor-noise seeds with a fixed-margin sweep, a pooled quantile margin and the adaptive margin. Vary aisle width, thin edges, scan sparsity and map delay. Remove one uncertainty input at a time. Plot the proportion of flights violating the clearance threshold against the proportion completing the inspection and return. Report collisions, unnecessary stops, mission time, tracking error, CPU/RAM and p50/p95/p99 latency alongside trial counts and uncertainty intervals.

Use NTU VIRAL UAV recordings to test timing and localization with real sensors. Use closed-loop simulation to evaluate decisions that change the subsequent trajectory. [NTU VIRAL data and calibration notes](https://ntu-aris.github.io/ntu_viral_dataset/)

## Delivery milestones

| Weeks | Deliverable | Acceptance evidence |
|---|---|---|
| 1–2 · complete | Warehouse, reference flight runner and independent geometric scorer | Known-gap tests plus two PX4 flights that follow their aisles, reach the inspection goal, return and land. [Reproduction instructions](../README.md#acceptance) |
| 3–4 | Replace truth feedback with LiDAR–inertial odometry | Reproducible bag replay, calibrated transforms and timing, trajectory errors on real UAV data. |
| 5–6 | Occupancy, ESDF and fixed-margin planner | Complete a sensor-driven round trip and reproduce its map, setpoints and actual clearance. |
| 7–9 | Implement and calibrate body-aware clearance in C++ | Compare fixed and adaptive margins on held-out layouts and publish ablations. |
| 10–12 | Integrate global corrections and profile the full system | Loop-closure stress tests, latency under load, paired benchmark and a documented failure analysis. |

The portfolio demo pairs two runs in the same warehouse under different sensor conditions. Show the map, predicted clearance, measured clearance and planner decision at the same timestamp. Publish the comparison plot, replay commands and hardware/software configuration alongside the demo.
