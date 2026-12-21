# Temporal consistency archive

[Report](../../../docs/temporal-verification.md) · [Frozen criteria](../../../docs/temporal-protocol.md) · [Reproduction](../../../docs/temporal-replay.md)

## Inputs

- The estimated keyframe poses and original measurements come from the [05 and 07 graphs](../calibration/) and [00 graph](kitti00.json). Each NPZ includes estimated poses, timestamps and compact point sets for the frozen fault grid. The 07 cache also covers the 66–92 regression. The 00 cache includes the surviving 12–56 and 58–156 distractors for inspection. No pose references are embedded in these caches.
- The search radius is 8 m with at least 8 s and 100 m travelled. Distant queries deliberately bypass the radius. They select the most similar radial-height histogram at least 30 m away in odometry when the query index is divisible by four, start with the odometry rotation and set translation to zero.
- The grid changes one original loop at a time by 0.25, 0.50, 1 or 2 m in eight directions, or by ±2°, ±5° or ±10° in yaw. No extra drift is added. Each full graph has one clean control per backend and policy.

## Columns

| File | How to read it |
|---|---|
| `*-checks.csv` | Original and altered proposals. The four suffixes 0, 1, 2 and 3 correspond to j−2, j−1, j+1 and j+2. Anchor indices can repeat. `coverage` uses a fraction, `shift_m` and `rotation_deg` measure the SE(3) cycle correction. Empty diagnostics indicate no registration result. |
| `*-candidates.csv` | All queries before cooldown or graph caps. Projection uses radians for `yaw`. `icp=0` has no label. `reason` describes initial ICP failure or the old geometric decision. `verified` duplicates that geometric decision for comparison with the previous study. `upright` adds the exploratory single-pair surface test to geometry. |
| Both tables | `context` marks availability of the two disjoint windows. `delay_s` measures sensor time to j+2. `votes` counts supported scans and `cycles` counts those also passing motion consistency. The five binary policy columns are `icp`, `geometry`, `temporal`, `both` and `motion`. Accuracy uses reference error within 0.50 m and 3° together. |
| `*-solves.csv` | Paired GTSAM solves. `loops` counts retained factors. ATE uses rigid alignment, RPE uses pairs one second apart within 0.15 s. |
| `summary.csv` | Mean and maximum across cases in the same group. Better and worse counts compare paired RMSE to geometry with a 1e−8 m tolerance. |
| `confusion.csv` | Each row reports search volume, ICP survivors, evaluated registrations and accepted counts by reference accuracy. Filter `context_only=1` for the decision subset. |
| `decision.json` | Frozen regression and transfer criteria. False acceptance arrays are ordered nearby, forced distant. |
| `timing.csv` | Three repeats of each original and each 2 m case per verification policy. Geometry can short-circuit the combined policies. No timing is charged to the unfiltered baseline. |

The estimated poses, sampled scans, tables and [graphic](../../../media/temporal-votes.png) derive from [KITTI odometry](https://www.cvlibs.net/datasets/kitti/eval_odometry.php) by Andreas Geiger, Philip Lenz and Raquel Urtasun, *Are we ready for Autonomous Driving? The KITTI Vision Benchmark Suite*, CVPR 2012. [Dataset terms](https://www.cvlibs.net/datasets/kitti/) · [CC BY-NC-SA 3.0](https://creativecommons.org/licenses/by-nc-sa/3.0/). Changes under the same licence include scan correction, voxel sampling, odometry, registration, projected constraints, time windows, injected errors, scoring and visualization.
