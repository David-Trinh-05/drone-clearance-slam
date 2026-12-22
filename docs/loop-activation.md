# When should a drone act on a verified loop?

**The same rule wins on the final trajectory and loses on the poses available during the flight.** With synthetic drift on NTU VIRAL eee_02, keeping 25 of 188 verified loops reduced final position RMSE from 15.84 to **7.55 cm**. The first correction came after 261 seconds. Keeping each pose as it was emitted gave **13.61 cm**, behind 11.11 cm with every loop enabled.

[Predefined evaluation](https://github.com/David-Trinh-05/drone-clearance-slam/blob/2279a47b9e694d217cb7a5c2c4f61d1ad719f058/docs/activation-protocol.md) · [Decision code](../slam/activation.py) · [Emission replay](../slam/activation_emission.py) · [Results and reproduction](../results/slam/activation/)

![Two drone flights with artificial drift. The consensus gate inserts loops late and improves the final trajectory more than the immutable pose stream.](../media/loop-activation.png)

## A decision that uses only past proposals

The [weighting study](loop-density.md) showed that reducing every loop's influence helped both recordings. Here I asked whether to insert a loop at all. I kept the [deskewed search results](deskew.md) and the original independent [switch factors](../slam/gtsam/switch_factor.hpp). A switch reduces a loop's influence during optimization. The gate decides whether the optimizer receives it.

I drew on the use of consensus in [Latif, Cadena and Neira, Robust Loop Closing Over Time](https://webdiis.unizar.es/~ylatif/papers/RSS2012_RRR.pdf), pairwise agreement in [Mangelson et al., Pairwise Consistent Measurement Set Maximization](https://robots.engin.umich.edu/publications/jmangelson-2018a.pdf) and the back-end formulation of [Sünderhauf and Protzel, Switchable Constraints](https://nikosuenderhauf.github.io/assets/papers/IROS12-switchableConstraints.pdf). The following three-proposal test and thresholds are my engineering choices. It does not solve a maximum-clique problem or reimplement those papers.

1. Wait until keyframe j+2 for a verified match between frames i and j. Compose the estimated pose at i with the measured relative transform. Subtract the odometry pose at j in the same frame and wrap yaw. The resulting correction is a disagreement between estimators. Either can be wrong.
2. Require a translation magnitude between 0.25 and 2 m and at most 5° yaw disagreement. The single-proposal baseline stops here.
3. Search the past 12 seconds of eligible releases for two supporting proposals. For all three pairwise comparisons require translation corrections within 0.20 m and yaw within 2°. The six endpoints must be distinct. Anchor times must be at least 2 s apart, as must query times.
4. Add only the current edge if the triple passes. Earlier proposals may support it even when they were skipped. No retroactive insertions. Leica positions are reserved for evaluation.

For example, in the eee_02 unit-drift replay, query 244 matched frame 78. Its correction was (−0.310, −0.139, −0.185) m. Queries 234 and 240 supported it. Release at frame 246 triggered the first insertion. The [event log](../results/slam/activation/events.csv) stores both support IDs.

## Primary result on the final graph

All values are position RMSE in cm after one rigid alignment of the predicted Leica prism trajectory. The unit perturbation grows linearly to (0.50, 0.25, 0.05) m and 0.02 rad. It changes the odometry seen by the gate and optimizer. The scan search, verification, measurements and odometry noise bins remain frozen.

| Flight and chain | Never | Always | Single | Consensus | Inserted |
|---|---:|---:|---:|---:|---:|
| eee_02 recorded | 7.43 | 9.98 | 16.66 | 7.43 | 0/188 |
| eee_03 recorded | 11.54 | 12.42 | 11.54 | 11.54 | 0/84 |
| eee_02 unit drift | 15.84 | 10.26 | 12.62 | 7.55 | 25/188 |
| eee_03 unit drift | 19.97 | 12.22 | 12.54 | 12.14 | 4/84 |

The gate [passed the predefined final-graph criterion](../results/slam/activation/decision.json). It preserved both original trajectories by abstaining and recovered at least half the always-on improvement on both perturbed graphs. The advantage over always-on was only 0.81 mm on eee_03. Of 32 random subsets of matching size per flight, zero beat consensus on eee_02 and eight beat it on eee_03. A zero-size control on a recorded flight is simply odometry.

## What would have been available at the time?

At 75% of the keyframes, consensus had inserted zero loops on both unit-drift flights. Prefix RMSE was 12.99 and 15.03 cm, against 10.33 and 11.73 cm for always-on. These prefix scores motivated a **post-hoc** evaluation with immutable outputs.

At each insertion I solved the graph up to that release and emitted only its latest pose. Between insertions I propagated the next odometry increment. Earlier outputs were never overwritten. The full emitted trajectory is rigidly aligned only for scoring. This replay assumes instant computation on release and does not measure onboard latency.

| Unit drift | First insertion | Scorable frames from first insertion | Never | Always | Consensus | Largest instantaneous position correction |
|---|---:|---:|---:|---:|---:|---:|
| eee_02 | 261 s | 46/265 | 15.84 cm | 11.11 cm | 13.61 cm | 38.72 cm |
| eee_03 | 162 s | 17/142 | 19.97 cm | 12.71 cm | 17.89 cm | 39.26 cm |

The emitted positions improve over odometry under this perturbation, but acting late gives up much of the benefit. The last column measures the optimizer's change from the propagated pose at that instant. It is not a measured physical jump of the airframe. [Timeline](../results/slam/activation/trace.csv) · [All emission scores](../results/slam/activation/emitted.csv)

## Where the rule fails

* **Missed small drift.** At half the unit perturbation on eee_03 the gate rejected every loop. RMSE stayed at 14.87 cm while always-on achieved 12.30 cm.
* **Different candidates.** With the earlier fixed-pair measurements under unit drift the rule trailed always-on on both flights, 10.93 vs 10.58 cm and 12.60 vs 12.16 cm.
* **Driving transfer.** On KITTI 00 it used only one of 72 verified loops. Final RMSE reached 3.22 m, compared with 3.83 m for odometry and 1.05 m for always-on. The bounds are too restrictive to recover the full benefit here.
* **Coherent false matches.** In a [stationary synthetic test](../slam/test_activation.py), a solitary wrong correction was blocked. Three separate proposals with the same false 0.5 m shift caused the third one to pass. Pairwise consistency alone cannot establish correctness.

**Decision.** Keep this as an offline research option. The two familiar flights share a site, synthetic drift starts after front-end recording, and the decision uses no independent drift sensor. The next useful comparison is an earlier trigger with an explicit limit on correction steps, scored on emitted poses on a separate recording. No live PX4 or ROS control path changed.
