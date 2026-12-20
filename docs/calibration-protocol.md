# Held-out KITTI yaw uncertainty experiment

## Question and split

Does estimating separate odometry yaw noise for straight and turning motion improve over one constant learned on the same sequence? This is a follow-up to the [KITTI 06 sensitivity experiment](robust-transfer.md#kitti-failure-and-a-follow-up-experiment).

- Fit on **KITTI 06 only** using the existing 111 keyframes. This sequence motivated the hypothesis and is excluded from the test results. I inspected its distribution of estimated yaw rates before freezing the split.
- Evaluate **KITTI 05 and 07** separately. Keep both even if one yields few or no loops. Do not adjust the model, candidate filters, noise or solver based on their references. If there are no loops, report odometry calibration and the control only.
- Keep the [original KITTI front end](robust-replay.md#regenerate-the-external-graphs), including every tenth scan as a keyframe, ICP matching, four-loop limit, 8 m proximity, 8 s minimum delay and 100 m minimum travel. Use four KISS-ICP registration threads on the two new sequences to bound preprocessing time. Archive exact graph inputs for solver replay. Fit and score using the same Velodyne frame.

## Model freeze

Use the wrapped yaw discrepancy of each consecutive odometry edge against the relative reference rotation projected into the graph with the estimated tilts. Include the first interval. No trimming or estimated mean. Define a turn by the absolute wrapped odometry heading increment divided by elapsed time reaching 5 degrees per second. This is an average over each keyframe interval.

| Model | Odometry yaw standard deviation in radians per edge |
|---|---|
| original | 0.030 from the previous grid |
| tight | 0.003 from the exploratory sweep on 06 |
| pooled | Square root of the mean squared yaw discrepancy on 06 |
| motion | Separate values for low and high turn rate, with each variance shrunk toward the pooled variance using ten equivalent samples |

For group g, the motion variance is (sum of squared errors in g + 10 × pooled variance) / (number of samples in g + 10). An empty group inherits the pooled value. Apply a numerical floor of 0.00001 rad. All model inputs at inference come from odometry and timestamps. Leave translation, loop factors, initialization and the anchor fixed. The motion rule can learn either ordering of the two noise levels.

## Outcomes and decision

**Primary comparison.** For each route, compare motion against pooled with switchable constraints, no added drift and one 2 m fault. Report mean and maximum trajectory ATE RMSE over all eligible edge and bearing pairs, alongside the unmodified control. The motion model passes only if the mean improves and the maximum does not rise on **both** routes, with control degradation no greater than 0.01 m on either. An empty route makes the decision inconclusive. Also require lower mean yaw negative log likelihood on both routes before recommending a new calibration. No replacement of online defaults in this study.

**Secondary checks.** Include DCS, the original and tight settings, 0.25, 0.5 and 1 m faults and both drift conditions from the prior grid. Score one-second relative pose errors, target information weight and the identity of worst cases. Inspect paired differences at identical fault coordinates. Score yaw quality on the unmodified odometry using zero-mean Gaussian negative log likelihood in radians, mean squared standardized error, and coverage within 1.96 standard deviations. Report results per route, including the count of turns. The reference includes its own errors. Sequential samples and perturbations of a shared path are dependent. These data provide no independent safety guarantee or estimate of naturally occurring bad loops.
