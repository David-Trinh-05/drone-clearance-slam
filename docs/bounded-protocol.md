# Test plan for earlier loop activation and bounded correction

Freeze this plan and the selected rule before looking at any trajectory scores for NTU VIRAL **nya_01**, a separate recording inside Nanyang Auditorium. The [previous experiment](loop-activation.md) used eee_02 and eee_03. Both remain development flights. We will publish the held-out result even if the rule fails. No further tuning on nya_01.

## Development decisions

A lower threshold on 3D disagreement admitted several mostly vertical corrections on the original eee_02 recording. I tried horizontal disagreement next. The [development table](../results/slam/bounded/development.csv) covers nine 3D and eight horizontal thresholds and minimum ages on the two original chains and their unit perturbations. Among choices that kept recorded RMSE within 1 cm of odometry on each flight, the smallest mean unit-drift emitted RMSE gave a horizontal minimum of **15 cm** and minimum loop age of **20 s**. These are exploratory choices. The injected drift has a large horizontal component, so a vertical-only stress case is particularly important.

## Fixed rule

* Reuse the original FAST-LIO2 setup, compensated and resampled search, transfer thresholds, delayed verification at j+2, switch factors and odometry noise bins. For each release compare the measurement to odometry using the old [correction convention](../slam/activation.py). Require at least 15 cm of xy disagreement, at most 2 m of xyz and at most 5° absolute yaw disagreement. Require a gap of at least 20 s from anchor to query.
* Require one other eligible release within the last 12 s, four distinct scans, at least 2 s between anchors and between queries, corrections within 12 cm in xyz and 2° in wrapped yaw. Use the most recent compatible supporter and insert only the current loop.
* On each insertion optimize only the available prefix. Propagate the latest target and the previous emitted pose with the same odometry increment. A new solve supersedes the target. Move the output toward it by at most **5 cm in xyz norm and 0.25° in yaw per keyframe**. Continue on frames with no solve. This limits the extra adjustment relative to the propagated output. It imposes no bound on the physical motion, time derivative or cumulative correction.
* Compare never, always, old three-way consensus and the new pair rule. For all three active policies report immediate and bounded output. Hold the graph fixed within each such comparison. No stored output may change after release.

## Evaluation

Primary metric is Leica prism position RMSE on immutable keyframe outputs after one rigid alignment per stream over its valid timestamps. Ground truth is excluded from estimation. The alignment is for offline scoring. The replay assumes zero computation time, with no claim about control performance.

Use the recorded chain and the previous unit perturbation, linearly reaching (0.50, 0.25, 0.05) m and 0.02 rad on odometry. Keep scan processing and noise bins fixed. On **nya_01 alone**, require all of these for a pass.

1. Recorded bounded-pair RMSE is at most 1 cm above odometry.
2. Under unit drift the first pair insertion precedes the old consensus insertion. An absent insertion counts as infinity. Bounded-pair RMSE must be strictly lower than both immediate consensus and odometry.
3. Both bounded-pair runs respect the step limits within 1e-9 in metres and degrees.

Report comparison to immediate always-on separately, including any loss. Also report the old consensus with the same limiter and pair without it. Secondary stress cases on all flights include half, double, reverse, lateral, late and pure vertical drift reaching 0.50 m with zero yaw. No pooling of development and held-out scores. No pass based on a secondary case.
