# When two LiDAR loops agree on the wrong altitude correction

The new altitude rule lowered emitted position RMSE on all three flights under synthetic vertical drift. On the **original nya_01 recording**, two extra loops raised it from **7.13 to 10.84 cm**. This exceeded the 1 cm regression limit. I kept the previous horizontal rule as the comparison baseline and left this extension experimental.

[Plan frozen before scoring](https://github.com/David-Trinh-05/drone-clearance-slam/blob/6b43937dfdc4192e1ad3c23c07bd178e635544ab/docs/observability-protocol.md) · [Decision](../results/slam/observability/decision.json) · [Reproduce](../results/slam/observability/) · [Code](../slam/observability.py)

## Replaying the failure

At 271 s the measurement for frames 140–219 suggested a **+20.49 cm** vertical correction. An earlier proposal at query 213 suggested +17.61 cm. Two seconds later, frames 144–221 suggested +15.43 cm, with query 219 now acting as the supporting vote. Their standardized vertical weights were 0.715 and 0.563 for the two inserted loops, above the 0.50 threshold. Agreement and local surface sensitivity did not establish accuracy.

I replayed [all four subsets](../results/slam/observability/failure.csv) after observing the regression. I fixed the original votes and removed graph edges only. Each run kept the same odometry, switchable constraints and 5 cm correction limit. This isolates the consequences of inserted edges. It does not identify the source of the registration bias.

| Loops retained | Full-flight position RMSE | Post-release height RMSE |
|---|---:|---:|
| Neither | 7.13 cm | 4.80 cm |
| 140–219 | 11.67 cm | 19.50 cm |
| 144–221 | 9.68 cm | 14.67 cm |
| Both | 10.84 cm | 18.17 cm |

The middle column uses the predefined full-trajectory alignment. For the last column I fixed a single reference alignment using the 221 valid frames before the first release, then scored the same 105 remaining frames in every run. Both edges together moved the mean signed height error from −1.09 to +17.45 cm. The limiter spread a persistent error over several frames. [Deletion experiment](../slam/observability_failure.py) · [Proposal log](../results/slam/observability/events.csv)

## What changed on each flight

Position RMSE in centimetres for an artificial **+0.50 m z ramp**. Original uses the P5.11 pair gate. The next four columns all admit the same extra loops and vary only the graph information. The first insertion time refers to the extended gate.

| Flight | Original | Add altitude | Scalar | Diagonal | Full | Added loops | First insertion |
|---|---:|---:|---:|---:|---:|---:|---:|
| eee_02 | 14.261 | 9.791 | 9.717 | 9.625 | 9.630 | 41 | 243 s |
| eee_03 | 16.708 | 13.112 | 13.100 | 13.096 | 13.096 | 12 | 156 s |
| nya_01 | 15.591 | 12.094 | 12.091 | 12.093 | 12.091 | 23 | 320 s |

![Position errors and the isolated effect of changing the information matrix](../media/observability.png)

## Does the altitude error itself improve?

I added a [component audit](../slam/observability_axes.py) after inspecting the first results. Each reference trajectory is fitted to the emitted estimate, so z is the axis used for the injection. The audit checks every 3D residual magnitude against the frame log. This is an aligned position metric with no absolute altitude datum.

| Flight | Z RMSE, cm | Horizontal RMSE, cm | Original recording, cm | Standard mixed drift, cm | Negative z ramp, cm |
|---|---:|---:|---:|---:|---:|
| eee_02 | 12.44 → 6.28 | 6.97 → 7.30 | 7.43 → 7.43 | 10.49 → 10.47 | 14.62 → 9.10 |
| eee_03 | 12.68 → 6.89 | 10.88 → 11.14 | 11.54 → 11.54 | 11.93 → 11.83 | 16.43 → 13.38 |
| nya_01 | 14.36 → 9.94 | 6.08 → 6.89 | 7.13 → 10.84 | 11.98 → 11.82 | 15.91 → 11.01 |

Every arrow compares the original horizontal rule to the extended rule with full weighting. The first two columns use the positive z ramp. [Component scores](../results/slam/observability/components.csv) · [All 162 comparisons](../results/slam/observability/scores.csv)

## What changes if the geometric threshold is removed?

In a second [post-hoc check](../slam/observability_support.py) I bypassed only the Wzz threshold and compared the inserted query IDs. The counts below show how many insertions the threshold blocked. No graph was refitted for this diagnostic.

| Flight | Candidates below 0.50 | Original | Mixed | Up | Down |
|---|---:|---:|---:|---:|---:|
| eee_02 | 14 | 0 | 0 | 0 | 0 |
| eee_03 | 15 | 0 | 0 | 0 | 0 |
| nya_01 | 55 | 1 | 0 | 2 | 3 |

The threshold removed no insertions on either EEE flight in these cases. On the original nya_01 recording it removed query 253 while leaving the two harmful edges. [Threshold check](../results/slam/observability/support.csv)

**Which change helped?** Adding the altitude branch with nominal graph weights explains most of the gain. On the upward ramp the full matrix improved over nominal by 1.612 mm on eee_02, 0.162 mm on eee_03 and 0.023 mm on nya_01. It trailed the trace-matched scalar by 0.003 mm on nya_01. That difference has no practical significance here. The predefined test for a consistent directional advantage failed. All three horizontal errors increased on the upward ramp. The biggest increase was 0.81 cm on nya_01.

## Other failure cases

* With half the standard mixed perturbation on nya_01, the full rule raised RMSE from 9.68 to 11.71 cm. With a horizontal perturbation rotated 90°, error increased from 12.58 to 13.89 cm.
* The first insertion under positive vertical drift occurred after 320 s on nya_01. The branch still needs a revisit and enough consistent evidence.
* The yaw gain stays close to one on these scans. The current normalization offers little attenuation in yaw for this data. A synthetic wall tests directional ambiguity in isolation.

## What the geometry measures

This experiment starts with the [transfer matcher](../slam/transfer_loops.py), which uses point-to-point ICP. Treating its fixed-match Hessian as a calibrated covariance can be misleading when points are rematched. [Bonnabel, Barczyk and Goulette](https://arxiv.org/abs/1410.7632) analyze this distinction. [Tuna et al., X-ICP](https://arxiv.org/abs/2211.16335) motivated the use of directional information. The construction below is an engineering heuristic for this four-state graph. It does not reproduce X-ICP.

I kept the existing accepted transforms and reconstructed the deskewed, resampled scans. For each match I rotate the two scans into their respective gravity-aligned frames. Associate each transformed query point with a nearby anchor point and estimate the anchor normal from a local plane. For query point q, anchor p and unit normal n, the scalar point-to-plane residual and its row Jacobian are

~~~text
v = Rz(yaw) q
r = nᵀ(v + t − p)
J = [ nx, ny, nz, vx ny − vy nx ]
~~~

The translation and yaw columns have different units. I express a state perturbation in units of the nominal loop noise, with D = diag(0.045 m, 0.045 m, 0.05 m, 0.035 rad). For each correspondence set A = J D / (0.05 m). Average AᵀA over the valid correspondences to give H. This removes the direct dependence of curvature magnitude on sample count. The [frozen plan](observability-protocol.md) records the distance and planarity thresholds. With fewer than 80 correspondences the implementation assigns zero curvature.

For H = V diag(λ) Vᵀ, compute the dimensionless weight W and the pre-switch information Ω.

~~~text
g(λ) = 0.02 + 0.98 λ / (λ + 0.08)
W    = V diag(g(λ)) Vᵀ
Ω    = D⁻¹ W D⁻¹
~~~

A flat floor constrains vertical motion while offering no in-plane or yaw information in this model. On an inclined direction in XY, the weakest eigenvector can span both x and y. Dropping off-diagonal terms loses that direction. The [synthetic tests](../slam/test_observability.py) cover a floor, a rotated wall, a line, separated clouds, and an independently solved graph with x/z coupling.

The [Python adapter](../slam/native_graph.py) serializes the ten upper-triangular entries of R with RᵀR = Ω. The [C++ backend](../slam/gtsam/main.cpp) uses GTSAM's Gaussian square-root information inside the existing switchable loop factor. Odometry keeps its original noise model. Each switch can further reduce a loop's influence. A high entry in W means high local sensitivity on that axis. A wrong registration can still be locally well constrained.

## Why a second admission condition matters

A weight has no effect when the graph never receives a loop. The old rule required at least 15 cm of horizontal disagreement. I kept every original insertion and added an alternative for a vertical discrepancy of at least 15 cm, Wzz ≥ 0.50 and a revisit age of at least 60 s. Two eligible releases must agree within 8 cm in z and meet the independent endpoint, 3D and yaw checks in the [protocol](observability-protocol.md). Only the current loop enters the graph.

For example, on eee_03 under positive vertical drift, query 144 and anchor 87 had **1.51 cm of horizontal disagreement** and **−18.33 cm of vertical disagreement**. The z weight was 0.628. Query 141 supported the proposal. The new rule first inserted it at about 156 s, after two verification frames. The old rule missed every loop in this case.

## Scope

I replayed each prefix at a release, propagated the latest target and limited corrections to 5 cm and 0.25° per retained keyframe. Poses already emitted stayed fixed. Each trajectory was aligned once to available Leica prism positions for scoring. The solver had zero simulated latency. All drift was injected after retrieval and registration, so this comparison does not measure the effect of drifting pose estimates on search or deskew.

These are three previously analyzed recordings, with shared sensors and synthetic perturbations. Cases from the same flight are dependent. No onboard performance, certified uncertainty, or generalization to a fresh site follows from this replay. The control path is unchanged.
