# Do closely spaced loops deserve less weight?

**Reducing loop influence helped. Choosing which loops to downweight by time density gave no consistent advantage.** On both NTU VIRAL flights, a uniform reduction with the same total weight did slightly better in the predefined five-second test. Neither approach beat recorded FAST-LIO2 odometry.

[Protocol frozen before the runs](https://github.com/David-Trinh-05/drone-clearance-slam/blob/2a2d6a222f3659a07fb3b85c01c2930a2588ffcf/docs/loop-density-protocol.md) · [Policies](../slam/loop_density.py) · [600 conditions](../results/slam/density/scores.csv) · [Replay](../results/slam/density/README.md)

![The five-second density rule trails uniform scaling by a small margin. Thinning improves one flight and degrades the other.](../media/loop-density.png)

## Why match the total weight?

In the [deskew study](deskew.md), 267 fixed loop measurements improved after correcting each point for motion, yet both trajectories still lagged odometry. Adjacent scans may share surfaces and errors. A simple test is to reduce the influence of densely repeated observations. That experiment alone confounds two effects, less total weight and where that weight goes.

I kept the compensated ICP measurements, chain, noise model and switch priors fixed. Two loops count as neighbours if the earlier endpoints are within five seconds **and** the later endpoints are also within five seconds. For each loop I counted its neighbours including itself and assigned information scale $w_i=1/n_i$. For example, five neighbours including the loop give a scale of 0.2. I multiplied its four standard deviations by $1/\sqrt{w_i}$. The comparison assigns every loop on that flight the mean of those scales.

The sum of the scales goes from 190 to 48.60 on eee_02 and from 77 to 21.48 on eee_03. The two rules match that sum before optimization. Different endpoints affect different poses, and each switch is optimized separately. Equal sums therefore do not imply identical graph information or fitted switch values.

| Position RMSE, cm | eee_02 | eee_03 |
|---|---:|---:|
| Odometry only | **7.43** | **11.54** |
| All compensated loops, original weight | 10.19 | 12.34 |
| Local density | 9.48 | 12.04 |
| Uniform reduction, same total | 9.38 | 12.02 |
| Keep the first loop in each local neighbourhood | 8.98 | 12.90 |

The predefined rule had to beat both original and uniform weighting on each flight. It missed the uniform control by **1.04 mm and 0.19 mm** in RMSE. These small differences do not establish uniform weighting as generally superior. In 32 random permutations of the same weights per flight, 26 and 17 assignments scored lower than the density rule respectively.

## Do nearby measurements share error?

Using the two measured prism positions, I computed each projected loop's estimated endpoint distance minus the measured distance. I then checked whether neighbours tended to have similar signed errors with global Moran's I. The [implementation](../slam/loop_density.py) centers errors within each flight and excludes self-pairs from the statistic.

| Flight | Scorable loops | Neighbour links | Moran's I | Central 95% of 999 shuffled scores |
|---|---:|---:|---:|---:|
| eee_02 | 149 | 334 | 0.341 | −0.097 to 0.108 |
| eee_03 | 67 | 115 | 0.203 | −0.178 to 0.183 |

Both scores exceed their shuffled ranges. The second is close to the upper end. The shuffles are a descriptive reference. Repeated endpoints, motion and scene structure can all create local similarity. This one-dimensional error cannot identify a joint pose covariance. All 51 loops missing a Leica endpoint stayed eligible for the graph policies.

## Which findings survive a change of inputs?

**Thinning.** I visited loops in query time order and skipped those near any retained pair. On eee_02 this left 68 loops. Just 2 of 32 random subsets of size 68 had lower RMSE. On eee_03 this left 28 loops, and 25 of 32 equal-size subsets did better. Repeating the rule on the 188 and 84 loops from the full corrected search raised RMSE from 9.98 to 11.02 cm and 12.42 to 12.98 cm. The apparent win on the first fixed set disappeared.

**Window sensitivity.** The two-second rule edged out its uniform control on both fixed graphs. The ten-second rule trailed it on both. The table shows density / uniform RMSE in cm. I kept the five-second decision unchanged.

| Window | eee_02 | eee_03 |
|---|---:|---:|
| 2 s | 9.62 / 9.78 | 12.10 / 12.11 |
| 5 s | 9.48 / 9.38 | 12.04 / 12.02 |
| 10 s | 9.32 / 9.06 | 12.05 / 11.95 |

**Injected drift.** On the same fixed pairs with the earlier graph-only drift, the five-second density rule reduced RMSE from perturbed odometry at 15.84 and 19.97 cm to 9.95 and 11.82 cm. Uniform scaling gave 9.81 and 11.84 cm. The odometry noise bins and loop decisions used the recorded trajectory throughout.

**Decision.** I would keep automatic insertion disabled on these recordings. The next question is whether a robot can estimate when odometry has drifted enough for a loop to help. A useful test would freeze that decision rule before examining another route. Both flights here are familiar, from the same site. Counting neighbours uses the entire recording. This study makes no online timing or flight-control claim.
