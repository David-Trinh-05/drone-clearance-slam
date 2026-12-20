# Does turn-dependent yaw noise improve loop closure?

**Calibrating a single yaw scale helped under 2 m loop faults. Splitting the scale by turn rate added little.** On KITTI 05 the worst trajectory RMSE fell from 3.058 to 1.788 m with a constant learned on KITTI 06. The motion model reduced that maximum another 5.1 mm, but slightly increased the mean on both held-out sequences. I kept the online estimator unchanged.

[Protocol frozen before test scoring](https://github.com/David-Trinh-05/drone-clearance-slam/blob/293abbcf36ff856af8aaff34884bcfe2d4c40281/docs/calibration-protocol.md) · [All cases](../results/slam/calibration/) · [Reproduce](yaw-replay.md) · [Tests](../slam/test_yaw_calibration.py)

![A 2 m error on edge 2–107 at 225 degrees leaves 98.8 percent of its information in the fitted graph](../media/yaw-calibration.png)

## A loop can be wrong and cheap to fit

KITTI 07 has one accepted loop, between keyframes 2 and 107. With the motion model, the unmodified graph had 0.328 m aligned trajectory RMSE. I shifted the loop measurement 2 m along eight horizontal bearings one at a time. At **225°** the RMSE rose to **0.820 m**. The switch retained **98.82%** of the loop information. Relative to the unmodified solution, keyframe 109 moved **2.03 m** in the anchored frame.

I selected this case after scoring and [recomputed the cost](../slam/yaw_failure.py) from the optimized poses and switch. The objective sums half the squared whitened residuals, including the prior that pulls the switch toward 1.

| Cost term | Fitted graph | Force the only switch to zero and keep raw odometry |
|---|---:|---:|
| Position increments | 2.02558 | 0 |
| Yaw increments | 1.10318 | 0 |
| Loop after weighting | 0.04713 | 0 |
| Switch prior | 0.00028 | 8 |
| First pose prior | 0.00000 | 0 |
| **Total** | **3.17617** | **8** |

The switch prior contributes ½ × ((s − 1) / 0.25)². For s = 0 it costs 8 by itself. Every other term is nonnegative and raw poses attain zero for those terms with this single loop disabled. So 8 is the exact minimum with s fixed at zero. The fitted graph costs less. This rules out complete rejection as the global optimum here without assuming that the optimizer reached the global minimum. A partial reduction is still possible. Across [all eight bearings](../results/slam/calibration/failure.csv), the fitted information multiplier s² stayed above 0.97.

The solver could distribute the discrepancy over 105 consecutive increments. A small final residual alone gives little assurance that the resulting map is accurate. This explains why modifying only the yaw uncertainty can leave a bad loop influential.

## What I fitted

The [earlier sensitivity experiment](robust-transfer.md#kitti-failure-and-a-follow-up-experiment) used KITTI 06 to select a failure and examine noise levels. I kept that sequence for fitting only. The [model and evaluation rule](calibration-protocol.md) were committed before scoring 05 or 07. These are held-out recordings within KITTI's public training set. This experiment does not establish a geographic split or a KITTI leaderboard result.

For each consecutive pair on 06, I compared the odometry yaw increment with the reference relative rotation after projecting both into the same graph convention. The [calibrator](../slam/yaw_model.py) wraps angular differences and retains all 110 intervals. A turn is an absolute wrapped heading change divided by elapsed time of at least 5°/s. The rule sees only estimated motion at inference.

| Noise model | Standard deviation per odometry edge |
|---|---:|
| Original graph | 0.030000 rad |
| Tight setting from exploratory sweep | 0.003000 rad |
| Pooled estimate from all 110 intervals | 0.001304 rad |
| Motion model, below 5°/s (97 intervals) | 0.001263 rad |
| Motion model, at least 5°/s (13 intervals) | 0.001478 rad |

The pooled variance is the mean squared yaw error. In each motion group I add ten times that pooled variance to the sum of squared errors and divide by the group count plus ten. Shrinkage limits the influence of the 13 turning intervals. The [model file](../results/slam/calibration/model.json) includes the digest of the training graph. The pooled model is the primary baseline because it uses the same calibration data and changes only the number of noise levels.

## Results on unseen sequences

I processed all 2,761 Velodyne scans on 05 and 1,101 on 07. The resulting graphs had 277 and 111 keyframes. The fixed retrieval rule accepted four loops on 05 and one on 07. The primary endpoint uses switchable constraints, original odometry and a 2 m injected translation. All table entries are position RMSE in metres after a separate rigid alignment per run. Control retains all original registrations. The mean and worst columns cover 32 faults per model on 05 and eight on 07.

| Yaw model | 05 control | 05 mean | 05 worst | 07 control | 07 mean | 07 worst |
|---|---:|---:|---:|---:|---:|---:|
| Original | 1.4837 | 1.6877 | 3.0578 | 0.3326 | 0.7309 | 0.9121 |
| Tight | 1.4642 | 1.4965 | 1.9019 | 0.3272 | 0.6993 | 0.8518 |
| Pooled | 1.4754 | 1.4958 | 1.7875 | 0.3275 | 0.6815 | 0.8207 |
| Motion | 1.4761 | 1.4962 | 1.7824 | 0.3275 | 0.6818 | 0.8205 |

Relative to pooled, motion improved **1 of 32** individual cases on [05](../results/slam/calibration/kitti05.csv) and **2 of 8** on [07](../results/slam/calibration/kitti07.csv). The largest error on 05 occurred at edge 80–155 and 315° for both fitted models. Motion helped that case by 5.11 mm but increased mean RMSE by 0.405 mm. On 07 the maximum fell by 0.242 mm and the mean rose by 0.288 mm. These small differences describe numerical outcomes on shared graphs. They do not demonstrate a measurable physical improvement.

The worst original and pooled results on 05 involve different faults. The original worst case was edge 54–130 at 315°. On that exact fault, changing from original to pooled reduced the target weight from 0.6191 to 0.000061 and trajectory RMSE from 3.058 to 1.471 m. The two maxima summarize the entire fault grid.

The [evaluation](../slam/yaw_study.py) uses the same [4-DoF graph, KISS-ICP front end and relative pose metrics](robust-transfer.md#measurement-protocol-and-cost) as the earlier KITTI study. It keeps loop measurement noise, translation noise, the first-pose anchor, initialization and the GTSAM batch QR backend fixed. Each method sees the same odometry and ICP registrations. I change one accepted loop after registration. The fault magnitudes are 0.25, 0.5, 1 and 2 m. Each has eight bearings. The secondary conditions include DCS and a linear drift ending at (0.50, 0.25, 0.05) m and 0.02 rad of yaw.

Five edges × four fault magnitudes × eight bearings × two drift conditions give 320 fault cases. Four controls, four noise models and two solvers bring the total to **2,592 solves**. Each sequence retains the same matched positions and one-second pairs across all methods. The [full table](../results/slam/calibration/summary.csv) reports relative translation and rotation errors, changes for paired cases and the worst edge and direction per setting.

Kernel choice had a larger effect on 07 than switching between learned scales. At 2 m without extra drift, DCS with motion weighting reduced the target information below half in 6/8 cases and gave 0.482 m mean RMSE. Switchable constraints reduced it below half in 0/8 and gave 0.682 m. The corresponding DCS mean on 05 was 1.488 m versus 1.496 m with switches. This secondary comparison is based on only five accepted loops.

## Is the uncertainty credible?

The [diagnostics](../results/slam/calibration/quality.csv) compare yaw errors with predicted scales before graph optimization. For error e and standard deviation σ in radians, I score log(σ) + ½ log(2π) + ½(e/σ)². Smaller mean negative log likelihood is better. A calibrated zero-mean Gaussian model would have mean (e/σ)² near 1 and about 95% of errors within ±1.96σ. Consecutive errors can be correlated, and the reference trajectory and tilt projection contribute their own uncertainty.

| Sequence | Intervals / turns | Yaw RMSE | NLL pooled → motion | Mean squared standardized error, motion | Coverage, motion |
|---|---:|---:|---:|---:|---:|
| 05 | 276 / 60 | 0.002643 rad | −3.6693 → −3.7811 | 3.880 | 271/276 |
| 07 | 110 / 33 | 0.001029 rad | −5.4122 → −5.4137 | 0.589 | 107/110 |

Motion improved the one-step likelihood over pooled on both sequences, barely on 07. On 05, tight gave a lower NLL still (−4.5022). Coverage alone hides a tail problem. Two adjacent intervals on [05](../results/slam/calibration/kitti05-edges.csv), 150–151 and 151–152, account for **90.8% of the sum of squared yaw discrepancies**. Their signed errors are −0.0270 and +0.0319 rad. I retained both. A sign reversal around a shared keyframe is insufficient to isolate odometry, reference or synchronization error.

[KITTI's odometry benchmark](https://www.cvlibs.net/datasets/kitti/eval_odometry.php) warns that reference error can bias very short segments. I added a [supplementary distance check](../results/slam/calibration/distance.csv) outside the decision rule. For each start I take the first keyframe at least 100, 200, 400 or 800 m ahead along the reference path sampled at keyframes. I compare the wrapped endpoint yaw difference against the projected relative reference and sum the predicted incremental variances, assuming independent errors. Overlapping segments share most of their data. This is a diagnostic for yaw only.

The pooled model gave lower segment NLL in all seven available route and distance combinations. At 100 m, the pooled and motion scores were −4.063 and −4.053 on 05, and −4.163 and −4.148 on 07. Sequence 07 had no eligible 800 m segment. The small one-step improvement did not carry over to longer segments under this independence assumption.

## Decision and limits

The [frozen rule](../results/slam/calibration/decision.json) required lower mean fault RMSE and yaw NLL, no increase in worst fault RMSE and at most 1 cm degradation in the unmodified control, separately on both routes. The motion model missed the mean RMSE requirement on **both**. The fitted constant remains a useful offline baseline. The next discriminating experiment would test independent geometric evidence for loop acceptance, specifically when only one revisit constrains the entire route.

I repeated the solver grid using frozen odometry and loop measurements. The archived scores describe a limited set of repeated interventions on two vehicle recordings. Transfer to a UAV, the prevalence of natural loop errors and real-time performance remain untested here. See the [input provenance](../results/slam/calibration/README.md) and [replay instructions](yaw-replay.md).
