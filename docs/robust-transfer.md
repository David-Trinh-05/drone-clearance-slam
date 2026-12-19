# When does a pose graph trust a bad loop?

On KITTI 06, biasing one loop by 2 m gave **1.383 m mean trajectory RMSE with Gaussian noise, 0.680 m with Cauchy, 0.491 m with DCS and 0.471 m with switchable constraints**. Yet one faulty loop retained 93.3% of its information under the switch model. I tested why a backend can fit a bad measurement so well.

![Average trajectory error by method for five recordings with one loop biased by two metres](../media/robust-transfer.png)

[All 4,136 solves](../results/slam/robust/) · [Grouped results](../results/slam/robust/summary.csv) · [C++ switch factor](../slam/gtsam/switch_factor.hpp) · [Experiment](../slam/robust_study.py) · [Tests](../slam/test_robust.py) · [Reproduce](#reproduce)

## Comparing like with like

I froze **16 accepted loops** across five recordings. Every method starts at the same odometry poses with the same measurements and uncertainties for a given case. Each fault changes one local horizontal translation after registration. The other components, other loops and odometry remain fixed. Reference poses are available only to scoring and the separate edge audit.

| Recording and individual solves | Sensor and setting | Keyframes | Loops | Matched positions | 1 s pairs |
|---|---|---:|---:|---:|---:|
| [NTU VIRAL eee_02](../results/slam/robust/eee_02.csv) | UAV, LiDAR + IMU | 92 | 4 | 5,146 | 4,222 |
| [NTU VIRAL eee_03](../results/slam/robust/eee_03.csv) | UAV, same site | 97 | 2 | 2,779 | 2,282 |
| [KITTI 06](../results/slam/robust/kitti06.csv) | Vehicle, outdoor Velodyne | 111 | 4 | 111 | 110 |
| [Newer College, Maths Medium](../results/slam/robust/math.csv) | Handheld outdoor Ouster | 177 | 3 | 177 | 176 |
| [TUM fr1/room](../results/slam/robust/room.csv) | Indoor handheld depth camera | 91 | 3 | 91 | 89 |

- Test 0.25, 0.5, 1 and 2 m at eight bearings separated by 45°. Use original odometry and a second condition with linear drift ending at (0.50, 0.25, 0.05) m and 0.02 rad in yaw. Recompute consecutive increments for each condition. A direction of added drift can partially cancel existing error.
- This gives 16 × 4 × 8 × 2 = **1,024 injected cases**. Add one unmodified control per sequence and drift condition, then run four methods. The controls retain real registration errors. Reusing a small number of loops makes the cases dependent. They cannot estimate natural failure rates.
- Pose state is xyz plus yaw. The first node has a tight prior. Odometry factors are Gaussian. Batch Levenberg–Marquardt uses multifrontal QR for all four methods. In a three-node regression with a single 1 m outlier, the default linear solver stopped at the initial switch value of 1 on this host. QR reached 0.0252, consistent with the fixed-pose optimum. The [regression](../slam/test_robust.py) checks this case, switch ordering, tilt projection, pose metrics and recorded solutions.

For a loop residual with squared whitened norm **q**, the table gives its final information multiplier. This diagnostic describes the fitted solution. It is not a probability that a loop is correct.

| Method | Multiplier | Implementation |
|---|---|---|
| Gaussian | 1 | Fixed diagonal noise |
| Cauchy | 16 / (16 + q) | GTSAM block estimator, scale 4 |
| [Dynamic Covariance Scaling](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/agarwal13icra.pdf) | min(1, 32 / (16 + q))² | [GTSAM 4.2 DCS](https://github.com/borglab/gtsam/blob/4.2/gtsam/linear/LossFunctions.cpp), parameter 16 |
| [Switchable Constraints](https://nikosuenderhauf.github.io/assets/papers/IROS12-switchableConstraints.pdf) | s² | One unconstrained scalar per loop, initialized at 1. The linear switch multiplies the residual by s with an independent prior of 1 ± 0.25. |

The switch cost, up to a common factor, is **s²q + 16(s − 1)²**. For fixed poses it is minimized at **s = 16 / (16 + q)**. The implementation jointly optimizes poses and switches. I used the same numerical scale throughout the study. Equal scale does not imply equal treatment of moderate errors.

## Results by recording

Values below are **metres**. Raw is the original odometry without graph correction. Control uses the unmodified graph with switchable constraints. The last four columns are means of individually aligned trajectory RMSEs over directions and target edges at 2 m with no added drift. Panels above use different scales. Compare methods within a row.

| Recording | Raw | Control | Gaussian | Cauchy | DCS | Switch |
|---|---:|---:|---:|---:|---:|---:|
| eee_02 | 0.074 | 0.092 | 0.521 | 0.214 | 0.087 | 0.087 |
| eee_03 | 0.117 | 0.144 | 0.663 | 0.359 | 0.143 | 0.143 |
| KITTI 06 | 0.543 | 0.366 | 1.383 | 0.680 | 0.491 | 0.471 |
| Maths | 2.332 | 2.139 | 2.394 | 2.263 | 2.217 | 2.208 |
| Room | 0.188 | 0.182 | 0.466 | 0.244 | 0.190 | 0.190 |

**What transferred.** For 2 m faults, DCS and switches both lowered mean RMSE relative to Cauchy on all five recordings, with and without injected drift. Their relative advantage varied sharply. The difference between Cauchy and switches was 21.6 cm on eee_03 and 5.5 cm on Maths without added drift. The Maths control already had over 2 m RMSE. Suppressing a loop cannot resolve that front-end error.

**Where the ranking changes.** At 1 m on eee_03, DCS gave 15.15 cm and switches gave 16.85 cm. On KITTI the order reversed at 45.45 and 43.77 cm. At 0.5 m on eee_02, every method landed between 15.6 and 15.7 cm. The unmodified graph also hurt both original NTU trajectories. With injected drift the eee_02 switch control instead reduced 15.78 cm to 8.91 cm. Blanket loop acceptance and a universal choice of kernel both lack support here.

### Consistency before and after optimization

The [innovation check](loop-stress.md#what-the-gate-measures) propagates first-order odometry covariance along the chain. It compares the squared Mahalanobis distance of a loop against 13.277, the nominal 99th percentile for four independent Gaussian components. It is diagnostic only. The model assumes independent increments and heuristic noise, and scan registration shares data with odometry. These counts do not establish calibrated uncertainty or posterior consistency.

| Bias | Cases across both drift settings | Pre-fit score above threshold | Cauchy weight < 0.5 | DCS weight < 0.5 | Switch weight < 0.5 |
|---|---:|---:|---:|---:|---:|
| 0.25 m | 256 | 6 | 0 | 12 | 16 |
| 0.5 m | 256 | 7 | 8 | 14 | 14 |
| 1 m | 256 | 10 | 15 | 185 | 176 |
| 2 m | 256 | 114 | 197 | 233 | 224 |

[All 16 original loop scores](../results/slam/robust/loops.csv) passed the pre-fit threshold. On Room, edge 10–76 had a score of 0.315 and 63% overlap, yet the reference comparison showed 0.373 m translation error and 17.19° projected yaw error. On Maths, one loop already had a switch weight below 0.002 in the control. A low target weight in a modified graph can reflect a problem present before injection.

### KITTI failure and a follow-up experiment

The unmodified edge **4–87** had 90.4% overlap and 5.5 cm translation disagreement with the reference. I added 2 m along negative local y (270°). The chain spans 83 odometry increments. Heading uncertainty propagates into lateral position on this long route. The pre-fit score was just 0.0144. The optimizer moved some nodes by up to **6.81 m** in the anchored frame relative to the control, leaving a small residual on the bad loop. Its switch weight was **0.933**, while aligned trajectory RMSE rose from 0.366 to **0.898 m**.

I then varied only the assumed odometry yaw noise. This [post-hoc sensitivity study](../results/slam/robust/yaw.csv) uses the same 32 KITTI faults at 2 m plus a control per setting, with no injected drift. The original setting repeats 33 main-grid rows. The 132 rows are reported separately.

![How the mean and the chosen 4–87 fault change with the assumed odometry yaw noise](../media/yaw-sensitivity.png)

| Yaw σ per edge | Control RMSE | Mean fault RMSE | Edge 4–87 at 270° | Its weight | Weights below half |
|---|---:|---:|---:|---:|---:|
| 0.030 rad | 0.366 | 0.471 | 0.898 | 0.933 | 24/32 |
| 0.015 rad | 0.366 | 0.467 | 1.052 | 0.853 | 24/32 |
| 0.0075 rad | 0.365 | 0.441 | 1.113 | 0.823 | 26/32 |
| 0.003 rad | 0.363 | 0.387 | 0.360 | 0.000059 | 30/32 |

At one quarter of the original yaw σ the mean improved while this failure got worse. At one tenth the same case was suppressed, but another still reached 0.798 m. Selecting 0.003 rad on this sequence would reuse the evaluation set for tuning. **I kept the production estimator unchanged.** A useful next test would estimate motion-dependent uncertainty on a separate route, freeze it and measure both mean and worst-case error on unseen routes.

## Measurement protocol and cost

For each solve I compute position ATE after a single proper rigid alignment with scale fixed at one. The CSV includes RMSE, p95 position error and the RMSE difference from the control for that method and drift setting. On external recordings I interpolate reference position linearly and attitude with SLERP, exclude gaps above 250 ms, and compare relative poses at the nearest keyframe to one second (±150 ms). Translation is compared in the starting sensor frame and rotation uses the SO(3) angle. For NTU the Leica measurements give positions only. I apply the [prism correction and continuous one-second displacement protocol](solver-study.md) over the full trajectory and leave pose RPE blank.

| Switch control, original odometry | Translation RPE RMSE | Rotation RPE RMSE | Displacement RMSE |
|---|---:|---:|---:|
| eee_02 | — | — | 0.0455 m |
| eee_03 | — | — | 0.0699 m |
| KITTI 06 | 0.0753 m | 0.106° | — |
| Maths | 0.7207 m | 6.299° | — |
| Room | 0.1278 m | 6.972° | — |

On a shared i7-13700H I timed graph assembly from parsed factors and batch optimization, one solve per grid row. The method order rotates between cases. TBB, OpenBLAS and OpenMP were limited to one worker. Process launch, parsing, scan processing, Python and reference scoring are excluded. Percentiles pool 1,034 different graphs per method, so these measurements mix problem difficulty and host load. They cannot predict an online control deadline.

| Method | Wall p50 | Wall p95 | Mean CPU |
|---|---:|---:|---:|
| Gaussian | 3.54 ms | 7.39 ms | 4.13 ms |
| Cauchy | 5.00 ms | 18.14 ms | 7.10 ms |
| DCS | 5.38 ms | 16.77 ms | 7.01 ms |
| Switch | 5.21 ms | 10.81 ms | 5.82 ms |

## Reproduce

[Build, input files, frame conventions and replay commands](robust-replay.md) · [Frozen graphs and results](../results/slam/robust/) · [Prior NTU stress test](loop-stress.md)

I repeated loop extraction from cached external scans and reran all four methods on the five graphs. All non-timing CSV columns matched at the archived precision on this machine. The tests also compare 776 overlapping Gaussian and Cauchy rows with the prior NTU study. Repeated graph solves do not validate the original sensor calibration. Each external domain contributes one sequence. Front ends, hardware, recording length and reference protocols vary, so this study supports a within-recording comparison of backend responses only.
