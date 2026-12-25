# Can a drone correct height drift sooner?

On the original NYA flight, [checking both LiDAR proposals](height.md) blocked two harmful loop corrections. With an injected 50 cm upward drift, that rule took 370 seconds to act. I kept two-proposal consensus, checked the current height against reserved points and blended the two heights before the GTSAM solve. The first vertical update arrived at **320 seconds**, and emitted 3D position RMSE fell from **14.95 to 11.76 cm** on this case.

[Plan frozen before scoring SBS 01](https://github.com/David-Trinh-05/drone-clearance-slam/blob/33c9a9a8fc3a2a18655c819cbafb2099f64b8254/docs/adaptive-protocol.md) · [Code](../slam/adaptive.py) · [Reproduce](../results/slam/adaptive/)

![Position RMSE, time to the first vertical correction and original and downward cases on five flights](../media/adaptive.png)

## Paired results

Each cell gives the **8 cm two-vote policy → full proposed method**. Errors are 3D position RMSE in centimetres. Time is measured from the first keyframe on the upward ramp. A dash means no vertical insertion. The final flight was held out.

| Flight | Recorded | Up 50 cm | Down 50 cm | First up (s) | Extra up factors |
|---|---:|---:|---:|---:|---:|
| eee_02 | 7.43 → 7.43 | 9.51 → 8.85 | 9.63 → 9.51 | 249.0 → 243.0 | 32 → 39 |
| eee_03 | 11.54 → 11.54 | 15.56 → 13.07 | 13.45 → 13.33 | 156.0 → 156.0 | 4 → 10 |
| nya_01 | 7.13 → 7.13 | 14.95 → 11.76 | 11.32 → 10.27 | 370.0 → 320.0 | 9 → 17 |
| sbs_02 | 7.28 → 7.28 | 9.06 → 8.70 | 9.40 → 8.98 | 179.0 → 179.0 | 26 → 33 |
| sbs_01 | 8.90 → 8.90 | 10.51 → 10.18 | 11.20 → 11.20 | 209.0 → 180.0 | 5 → 12 |

**The full method passed the [frozen criteria](adaptive-protocol.md).** On the four development flights, upward RMSE improved on all four. The mean time to first vertical insertion fell from 238.5 to 224.5 seconds. All six previously harmful insertions stayed out of the original recordings. Every flight beat the horizontal baseline on the upward ramp and respected the step limits across all nine profiles.

**Held-out flight.** On sbs_01, the first vertical insertion came 29.0 seconds earlier and upward RMSE improved by 3.33 mm. The first added pair was 96–168, with a gap of 12.46 cm. The 95th percentile error increased from 15.53 to 15.82 cm. Downward RMSE was essentially unchanged. The [1× FAST-LIO2 replay](../results/odometry/sbs_01.json) yielded 3,050 odometry poses. Of 5,623 Leica samples, 5,353 matched odometry. The graph scored 267 of 331 keyframes with reference coverage. I used the first completed replay.

**Where it got worse.** On the NYA lateral perturbation, an extra vertical edge entered the graph and RMSE rose from 12.49 to 13.06 cm. This was the largest regression against the earlier two-vote policy across the 45 flight and perturbation combinations.

The edge was **140–219**, one of the original problem pairs. The same ICP estimate of −71.13 cm faced two different reserved-point estimates. On the recording the gap was 14.51 cm and the pair failed. Changing the XY association under lateral drift reduced the gap to 12.71 cm, just below the 13 cm cap. This pair is a useful regression case for future checks of sensitivity to horizontal error.

### One decision at 320 seconds

On the upward NYA ramp, keyframes 144 and 259 passed the geometric checks with support from query 256. ICP estimated a relative height of −68.47 cm. The reserved returns gave −80.51 cm. Their 12.04 cm difference exceeded 8 cm but fell within 13 cm. The graph received −75.00 cm after a 54.2% contribution from the second estimate. I kept 56.1% of the original Z information. The [event log](../results/slam/adaptive/events.csv) records those values before optimization.

## Which change helped?

The table below uses the upward ramp only. All eight trials per row use the same scans and candidate stream. Lower RMSE in centimetres is better. The policy definitions follow below.

| Flight | pair | full | verified | current | gate | blend | weight | adaptive |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| eee_02 | 14.26 | 9.63 | 9.51 | 9.37 | 9.21 | 8.85 | 9.22 | 8.85 |
| eee_03 | 16.71 | 13.10 | 15.56 | 14.35 | 13.15 | 13.08 | 13.13 | 13.07 |
| nya_01 | 15.59 | 12.09 | 14.95 | 14.67 | 12.16 | 11.75 | 12.18 | 11.76 |
| sbs_02 | 13.87 | 8.95 | 9.06 | 9.28 | 8.70 | 8.70 | 8.71 | 8.70 |
| sbs_01 | 13.15 | 10.88 | 10.51 | 10.24 | 10.30 | 10.18 | 10.31 | 10.18 |

Relaxing the admission rule helped most on NYA. Blending the two heights then reduced RMSE another 0.41 cm. On sbs_01 the wider gate alone performed slightly worse than the 8 cm current check. Blending recovered the difference. Changing only the information weight had little effect across these flights.

**Does the threshold need to vary?** A [secondary comparison](../results/slam/adaptive/ceiling.csv) kept the same blend and weights and fixed the threshold at 13 cm. Of 267 eligible proposal occurrences across all profiles, 232 were already at that cap, including all 27 on sbs_01. Only query 288 on the sbs_02 upward ramp changed admission. The constant rule gave 8.7026 cm versus 8.7046 cm. These data give no evidence that varying the threshold helps over a constant 13 cm with the same blend and weights.

## From reserved points to a graph factor

I kept the [previous return split](height.md). ICP uses one return per deskewed 0.6 m voxel. The remaining indices supply a second estimate of relative height. That estimate uses estimated tilt, XY displacement and yaw for correspondence search. Its mode is selected without the proposed ICP height or odometry Z. Both estimates share LiDAR, motion compensation and attitude errors.

For each reliable mode I measure the median absolute deviation **M** of inlier heights and the number **K** of occupied azimuth sectors in the anchor frame. The eight sectors each span 45°. Removing each occupied sector in turn gives K medians. **J²** is their sum of squared deviations from their mean multiplied by (K − 1)/K. A single sector gives J = 0 and the largest support penalty. This jackknife holds the winning mode fixed, so it misses switches between modes. **R** is the ratio of runner-up to winning votes.

With distances in metres, the two variance proxies are

~~~text
v = 0.02² + (1.4826 M)² + J² + (0.05 R)² + (0.04 / K)²
u = 0.05² / Wzz
~~~

Here Wzz is the diagonal Z entry of the [dimensionless directional information](observability.md). The ICP scale uses the local conditional precision for Z. It is not a marginal pose covariance. The 2 cm floor and angular support penalty limit confidence on flat or poorly distributed returns. The coefficients are engineering choices.

### Admission and weighting

Keep the earlier horizontal route unchanged. For an additional vertical proposal, require the previous geometric and two-proposal agreement checks. Only the **current** proposal needs a reliable height vote. Require at least 30 inliers, 1.25 times the runner-up support and a gap no larger than the threshold below. The 13 cm cap was selected with knowledge of six development failures. Their gaps ranged from 14.32 to 19.67 cm.

~~~text
gap       = reserved_z − icp_z
threshold = min(0.13, 2 sqrt(u + v))
share     = u / (u + v)
used_z    = icp_z + share × gap
variance  = (1 − share) u + share v + share (1 − share) gap²
gain      = min(1, u / variance)
D         = diag(1, 1, sqrt(gain), 1)
W_new     = D W D
~~~

The blend uses normalized inverse variances. The mixture variance includes disagreement between the two estimates. This construction avoids assuming that the two estimates are independent. The gain never increases the Z diagonal. Scaling both row and column preserves symmetry and positive definiteness and scales the Z cross terms by the square root of the gain. Other coordinates of the measurement stay fixed.

The [existing GTSAM interface](../slam/native_graph.py) packs each full information matrix for the C++ solver. Each solve gets only the graph prefix through the release frame. A [bounded output](../slam/bounded.py) limits the change to 5 cm and 0.25° per keyframe. The first vertical insertion is measured in recording time. Neither that timestamp nor the replay score measures onboard computation time.

## What is being compared?

| Policy | Additional altitude check | Height and information |
|---|---|---|
| pair | No vertical branch | Nominal horizontal baseline |
| full | Previous geometric consensus | ICP with full directional weights |
| verified | Both proposals pass 8 cm | ICP with full directional weights |
| current | Current proposal passes 8 cm | Same |
| gate | Current proposal passes the adaptive limit | Same |
| blend | Same adaptive admission | Blended Z only |
| weight | Same adaptive admission | Original ICP with information scaling only |
| adaptive | Same adaptive admission | Blended Z and scaled information |

The first four policies reproduce 144 archived trials on the development flights. The remaining four share the same insertion IDs within each case. The unit, half, double, reverse, lateral and late mixed perturbations use the [original definitions](../results/slam/activation/). A separate downward ramp reaches −50 cm. All perturbations modify the odometry graph after registration. I recompute XY associations under each profile, while keeping deskew and ICP fixed.

## Scope and limitations

The score uses 3D prism position error after one rigid alignment per emitted trajectory. Reference data is excluded from admission and factor assembly. The separate [scale diagnostic](../results/slam/adaptive/calibration.csv) compares reliable original votes with the relative height of a body path inferred from aligned Leica positions and estimated attitude. It uses only pairs with reference coverage at both ends. This is a proxy with its own orientation error. Across flights, 46% to 71% of the reliable recorded votes fell within one estimated scale of that proxy. Measurements share scans, so the reported counts do not represent independent samples.

Only one recording was kept separate for this evaluation. It comes from the same site as sbs_02. The graph interventions cannot establish robustness to failures of the underlying odometry, calibration or scan matcher. The experiment leaves the live controller unchanged.

[Reproduction guide](../results/slam/adaptive/) · [All scores](../results/slam/adaptive/scores.csv) · [Decision](../results/slam/adaptive/decision.json) · [Tests](../slam/test_adaptive.py)
