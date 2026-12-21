# Can a loop closure pipeline calibrated on roads help a drone?

**I would leave automatic loop insertion off for these flights.** On NTU VIRAL eee_02, 142 of 149 measurable matches passed the 8 m place test. Adding the verified constraints still increased position RMSE from **7.43 to 11.63 cm**. A second flight showed the same direction. On a handheld recording the verifier rejected every proposal.

[Protocol committed before scoring](https://github.com/David-Trinh-05/drone-clearance-slam/blob/9b16507bc99757cefdca6bab2be24ed33ab63db6/docs/cross-protocol.md) · [Front end](../slam/cross_front.py) · [Graph and scoring](../slam/cross_study.py) · [Replay and attribution](../results/slam/cross/README.md)

![Recorded and drift-injected flights, comparing odometry to the same loop measurements](../media/cross-dataset.png)

## One pipeline, five recordings

I connected [Scan Context retrieval](place-recognition.md), grid-seeded ICP, [geometric checks](geometric-verification.md) and [four neighbouring scans](temporal-verification.md) to a gravity-aligned GTSAM graph. I kept the [motion-dependent yaw noise](yaw-calibration.md) and [switchable constraints](robust-transfer.md) fixed. The cutoff and yaw scales came from KITTI 06. The routes had appeared in earlier component studies. Here each query had to retrieve its own candidate and carry it through verification to a trajectory estimate.

All 1,116 eligible queries used at least 20 seconds of history. Retrieval had no pose prior. Registration got one candidate above the score threshold, with no retry. Verification used local odometry and could wait for two future keyframes. The optimizer received every surviving original measurement. The front end never saw reference positions.

| Recording | Keyframes scored / total | Above cutoff → ICP → final | Within 8 m / known | Unknown final | Odometry → graph RMSE (m) |
|---|---:|---:|---:|---:|---:|
| KITTI 06, calibration | 111/111 | 24 → 24 → 23 | 23/23 | 0 | 0.543 → 0.377 |
| KITTI 00, control | 455/455 | 194 → 181 → 72 | 61/72 | 0 | 3.829 → 1.051 |
| Newer College Maths | 177/177 | 11 → 11 → 0 | — | 0 | 2.332 → 2.332¹ |
| NTU VIRAL eee_02 | 265/302 | 223 → 203 → 190 | 142/149 | 41 | 0.074 → 0.116 |
| NTU VIRAL eee_03 | 142/171 | 114 → 92 → 77 | 62/67 | 10 | 0.115 → 0.166 |

¹ With no loops, the system returned odometry without a solve. Unknown pairs had at least one endpoint without a usable reference. They stayed in the graph but were excluded from place precision. Each trajectory received one rigid alignment with scale fixed. Flight scores compare the predicted Leica prism position to the measured prism. Leica supplies no orientation target. The keyframes and the loops differ from the [earlier flight graph](solver-study.md), so its absolute errors are separate measurements.

**None of the three transfer recordings passed all criteria.** Each needed a scorable edge, ≥95% precision among known pairs within 8 m and no increase in RMSE on the original chain. KITTI 00 illustrates why those metrics deserve separate columns. Eleven accepted matches exceeded 8 m, yet switchable constraints improved the trajectory. On those same 72 edges, Gaussian weighting gave 65.14 m RMSE and DCS gave 1.83 m.

## Where the result changes

**Search.** At 8 m the context descriptor beat the radial histogram on Maths (23 vs 16 first hits in 37 opportunities) and eee_03 (83 vs 77 in 113). On eee_02 it trailed by one (175 vs 176 in 246). At 2 m on that flight the gap grew to 86 vs 102 first hits in 121 opportunities. [Both radii and every stage](../results/slam/cross/stages.csv)

**Verification.** On Maths, [query 55 chose frame 34](../results/slam/cross/math.csv). The two reference positions were 1.51 m apart. The geometry check passed and all four scans supported the overlap. Zero of the four independent fits met the motion consistency rule. This was the last remaining candidate. A zero false-accept count here comes with zero useful constraints.

**Trajectory.** I checked whether discarding unscored or distant pairs alone could fix the flight result. This [post-hoc diagnostic](../slam/cross_diagnostic.py) deliberately uses reference labels and is excluded from the transfer decision.

| Flight | Odometry | All final edges | Known endpoints only | Known ≤8 m | Known ≤2 m |
|---|---:|---:|---:|---:|---:|
| eee_02 | 7.43 cm | 11.63 cm | 11.93 cm | 12.08 cm | 14.53 cm |
| eee_03 | 11.54 cm | 16.65 cm | 16.66 cm | 16.49 cm | 16.67 cm |

The increase persists even after retaining just 82 and 20 close pairs respectively. Physical proximity does not establish the accuracy of the estimated relative transform. These subsets also change graph connectivity, so they cannot identify the cause.

**Sensitivity to drift.** I reused the exact same loop measurements and decisions and added a time-linear offset ending at (0.50, 0.25, 0.05) m and 0.02 rad to the input chain. RMSE then fell from 15.84 to 12.04 cm and from 19.97 to 16.36 cm. This tests a graph perturbation only. The front end never ran on a drifted sensor stream.

## What this establishes

The offline pipeline can recover useful corrections on some chains. It has no demonstrated rule for deciding when those corrections outweigh the accuracy of the original odometry. A useful next experiment would keep the candidate pairs fixed, compare raw and motion-compensated Ouster registration, and inspect residuals by speed before testing on another flight.

These adjacent observations are correlated. Both flights come from the same environment. Sensor preprocessing, odometry and motion all vary across datasets. This comparison supplies neither independent-trial confidence bounds nor a hardware flight validation. No live PX4 behaviour changed.
