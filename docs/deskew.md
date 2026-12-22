# How much of the flight error comes from motion during a LiDAR sweep?

The [earlier replay](cross-dataset.md) found that adding verified loops made both recorded flights less accurate. I revisited the same 267 pairs, this time accounting for when each point was measured during a roughly 100 ms sweep. **Position RMSE fell by 1.45 cm on eee_02 and 4.30 cm on eee_03.** On both flights FAST-LIO2 alone still had the lowest error.

[Frozen comparison](https://github.com/David-Trinh-05/drone-clearance-slam/blob/0af80d13ccc91584f95de149760444c17764a3be/docs/deskew-protocol.md) · [Point transforms](../slam/deskew.py) · [Paired ICP](../slam/deskew_front.py) · [Reproduce](../results/slam/deskew/README.md)

![Paired trajectory comparison and individual displacement errors on two flights, with 122 of 149 and 51 of 67 measured distances improving](../media/deskew.png)

## Isolate the point correction

A drone can translate and turn between the first and last returns of a scan. For each return, I first added the calibrated LiDAR-to-body offset (−0.050, 0, 0.055) m. Let that body point be $b_t$. With estimated body-to-world orientation $R_t$, position $p_t$ and scan end $e$, the same return expressed at the end is

$$b_e = R_e^T R_t b_t + R_e^T (p_t-p_e).$$

I used linear position interpolation and quaternion SLERP on recorded FAST-LIO2 poses. Translation alone keeps the first term equal to $b_t$. Rotation alone omits the second term. The timing comes from the Ouster header plus each point's nanosecond offset. Compensation consumes no Leica labels. This is an offline interpolation between odometry samples, with no claim of causal onboard timing.

I verified the uncorrected clouds against the original cache, then fixed the individual returns chosen by the original 0.6 m voxel filter. All variants used the same pairs and original grid seeds. Only the points entering ICP changed. The graph kept its estimated roll and pitch, KITTI 06 yaw noise model, switchable constraints and batch QR solver. All 1,335 fits succeeded across five variants, including the separate resampling check.

| Position RMSE, cm | eee_02 · 190 pairs | eee_03 · 77 pairs |
|---|---:|---:|
| Odometry without loops | **7.43** | **11.54** |
| Original loops | 11.63 | 16.65 |
| Translation only | 9.90 | 14.04 |
| Rotation only | 11.86 | 15.31 |
| Translation and rotation, primary test | **10.19** | **12.34** |
| Both, pick new voxel representatives | 10.27 | 12.33 |

The primary test passed on both flights. Translation alone did slightly better on eee_02, while eee_03 benefited most from the combined correction on the original returns. Each trajectory was aligned once without fitting scale. The metric compares predicted and measured Leica prism positions at the same 265 and 142 valid keyframes respectively. Deltas use unrounded measurements.

Motion covered 296/302 and 167/171 sweeps. I kept the original points for the other ten because the full sweep could not be interpolated within the 0.25 s gap limit. These are included in the results. [Per-frame coverage](../results/slam/deskew/eee_02-frames.csv) · [All 28 conditions](../results/slam/deskew/trajectories.csv)

## Did the individual loops get better?

I applied each fitted graph transform to the prism lever arm and compared the implied distance between prism positions with the measured endpoint separation. Mean absolute distance error fell from **8.68 to 5.80 cm** and **13.11 to 9.45 cm**. This scalar check cannot validate direction or orientation. Of 267 pairs, 51 lacked one or both Leica endpoints. They stayed in the graph.

| Larger endpoint speed | eee_02, raw → corrected | eee_03, raw → corrected |
|---|---:|---:|
| Below 1 m/s | 8.57 → 5.73 cm (105) | 16.97 → 10.44 cm (25) |
| At least 1 m/s | 8.28 → 5.52 cm (37) | 10.31 → 8.18 cm (38) |
| Incomplete motion coverage | 12.49 → 8.35 cm (7) | 15.56 → 15.39 cm (4) |

Speed is displacement over one sweep divided by its duration. It does not include angular motion. A gap at one endpoint still permits correcting the other. The [two regression examples](../slam/test_deskew.py) were selected by speed alone. Both got worse on this distance check. In eee_03, frames 98 and 121 had a measured separation of 94.62 cm. The estimated separation moved from 84.78 to 106.75 cm, increasing absolute error from 9.84 to 12.13 cm.

## Let the pipeline choose again

I then resampled the compensated scans and reran retrieval, yaw alignment, grid initialization, ICP and the geometric and temporal checks on all 434 queries. The cutoff remained 0.667460566. These runs change which constraints reach the graph.

| Flight | Kept / added / removed pairs | Within 8 m among known, before → after | Unknown after | RMSE after |
|---|---:|---:|---:|---:|
| eee_02 | 141 / 47 / 49 | 142/149 → 138/147 | 41 | 9.98 cm |
| eee_03 | 59 / 25 / 18 | 62/67 → 67/74 | 10 | 12.42 cm |

The trajectory improved relative to raw loops while known place precision fell on both routes. Neither run met the earlier transfer criteria. With the same synthetic drift added **only to the graph chain**, the full pipeline yielded 10.26 and 12.22 cm against perturbed odometry at 15.84 and 19.97 cm. [Selection counts](../results/slam/deskew/stages.csv)

**Decision.** Keep automatic insertion disabled for this configuration. The comparison supports a contribution from within-sweep motion. It does not explain the remaining gap to odometry. These two flights share a site and the correction reuses the odometry that drives the graph. In a [follow-up study](loop-density.md), I held the corrected pairs fixed and measured the effect of downweighting closely spaced loops. No live flight software changed.
