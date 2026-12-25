# Can a second height check prevent a bad loop correction?

On the original **nya_01** recording, two loop closures increased emitted position RMSE from **7.13 to 10.84 cm**. I checked the proposed heights against points left out of ICP. Both estimates disagreed by more than 14 cm. Rejecting them restored **7.13 cm**. The cost showed up when I injected synthetic height drift into the graph. The first correction on the upward ramp arrived **50 seconds later**.

[Protocol frozen before scoring SBS](https://github.com/David-Trinh-05/drone-clearance-slam/blob/532f3bfc07e911d6b2c1fa2112539797105ec18e/docs/height-protocol.md) · [Run the study](../results/slam/height/) · [Inspect each decision](../results/slam/height/events.csv)

![Signed scan heights compared with the reserved-return tolerance and the aligned 3D errors for four flights](../media/height.png)

## Results in centimetres

Each cell gives **horizontal baseline → previous altitude rule → both votes checked**. Lower is better. The new flight is listed last. All four use the same settings.

| NTU VIRAL flight | Recorded | Mixed drift | +50 cm in Z | −50 cm in Z |
|---|---:|---:|---:|---:|
| eee_02 | 7.43 → 7.43 → 7.43 | 10.49 → 10.47 → 10.47 | 14.26 → 9.63 → 9.51 | 14.62 → 9.10 → 9.63 |
| eee_03 | 11.54 → 11.54 → 11.54 | 11.93 → 11.83 → 11.83 | 16.71 → 13.10 → 15.56 | 16.43 → 13.38 → 13.45 |
| nya_01 | 7.13 → 10.84 → 7.13 | 11.98 → 11.82 → 11.82 | 15.59 → 12.09 → 14.95 | 15.91 → 11.01 → 11.32 |
| sbs_02 | 7.28 → 12.39 → 7.28 | 9.92 → 9.82 → 9.82 | 13.87 → 8.95 → 9.06 | 14.23 → 9.99 → 9.40 |

**All four flights met the predefined criteria.** On the new SBS flight, the original recording returned to the 7.28 cm baseline from 12.39 cm. With +50 cm of injected drift, 26 extra constraints reduced RMSE from 13.87 to **9.06 cm** versus the horizontal baseline. The old altitude rule reached 8.95 cm on this perturbation. With −50 cm drift, the new check scored **9.40 cm** against 14.23 cm for the baseline and 9.99 cm for the old rule.

I would use this check when evaluating vertical corrections offline. I have left the flight controller and its default settings unchanged. On the four unperturbed recordings, the check matched the baseline by avoiding extra insertions. Its benefit over that baseline appears in the synthetic drift tests.

I selected **sbs_02** from [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/) before examining its scores. I replayed 3,732 horizontal LiDAR scans and 145,288 IMU messages at 1× through ROS 2 and FAST-LIO2. The [odometry audit](../results/odometry/sbs_02.json) reports 3,148 poses and a maximum gap of 1.82 seconds. The largest permitted interpolation gap was 0.25 seconds. Of 329 selected keyframes, 316 had coverage for full sweep compensation. The remaining 13 used the existing uncorrected fallback. Leica positions covered 270 keyframes for scoring. The high-rate odometry audit uses its own timestamps and is separate from the comparison above.

### The original SBS flight

The old altitude branch added four edges, all rejected by the new check. These are **all** additional edges on the unperturbed new recording. Each vote had enough support. Each failed the 8 cm agreement test. Three revisit anchor 28, so the four observations are correlated.

| Pair | ICP ΔZ (cm) | Reserved ΔZ (cm) | Leica proxy (cm) | Votes / runner-up |
|---|---:|---:|---:|---:|
| 53–196 | 21.19 | 38.71 | 41.13 | 221 / 5 |
| 28–286 | 10.51 | 24.83 | 30.35 | 421 / 11 |
| 28–290 | 35.84 | 18.76 | 22.30 | 586 / 12 |
| 28–292 | 1.25 | 20.92 | 22.57 | 627 / 5 |

The Leica proxy is a post-hoc diagnostic. The gate used only the gap between the first two columns of heights. [Recompute this table](../results/slam/height/README.md#inspect-the-held-out-edges)

## What the extra check costs

The original three flights pass the development criteria. On the upward ramp the gate retained **32/41** additional insertions on eee_02, **4/12** on eee_03 and **9/23** on nya_01. On nya_01, two candidates lacked reliable evidence, seven disagreed with the height vote and five lost their supporting peer. The first insertion moved from 320 to 370 seconds. The stricter gate improved on the horizontal baseline by only 0.64 cm there.

Checking just the current candidate also removed both bad insertions on the original nya_01 recording. On the three upward development cases, that simpler control scored **9.37, 14.35 and 14.67 cm**, better than the two-vote requirement in each case. I kept the original two-vote rule for the new flight as planned. A less restrictive check deserves a separate evaluation.

[All 180 results](../results/slam/height/scores.csv) · [Rejection breakdown](../results/slam/height/audit.csv) · [Per-frame trace](../results/slam/height/trace.csv) · [Decision](../results/slam/height/decision.json)

On the held-out upward case the two-vote check performed better than the current-only control (9.06 vs 9.28 cm). The order reversed on the downward case (9.40 vs 9.03 cm). In the SBS half-strength mixed case the stricter rule discarded a useful correction, raising RMSE from 9.47 to 9.75 cm versus the old altitude rule. The evidence supports a trade-off, with no consistently best policy.

## Why did the old gate accept these edges?

The [previous deletion study](observability.md) found that either extra edge could increase the original recording's position error. Query 213 supported 219, then 219 supported 221. The two insertions shared a chain of evidence.

I reconstructed all three deskewed matches from the saved return sets. The archived transforms were reproduced to within 1e-8 per coordinate using the original grid seed. The estimates below are signed heights of the query relative to its anchor, in centimetres.

| Pair | Odometry | ICP | Reciprocal ICP | Reserved points | Leica proxy | Vote gap to ICP |
|---|---:|---:|---:|---:|---:|---:|
| 123–213 | −104.83 | −87.22 | −85.44 | −98.83 | −101.85 | 11.61 |
| 140–219 | −91.62 | −71.13 | −75.13 | −85.65 | −82.61 | 14.51 |
| 144–221 | −83.08 | −67.65 | −72.44 | −84.94 | −82.85 | 17.29 |

The proxy uses an offline rigid alignment of the Leica prism path to estimated prism positions, then subtracts the lever arm using estimated attitude. It helps assess the sign and size of the discrepancy. Its accuracy depends on orientation and alignment. No reference position enters the check.

### What the sensitivity tests resolve

* **Initialization.** I reran the point-to-point solver with body-frame Z seeds of −50, −25, 0, +25 and +50 cm. Estimated level-frame Z spanned only 0.78 cm for 140–219 and 0.28 cm for 144–221. These two biased solutions were stable across that range.
* **Correspondences.** Under the original fit, 35.2% and 36.2% of forward matches inside 90 cm failed a reciprocal nearest-neighbor check. For 19.1% and 20.9%, the next nearest point was within 5 cm of the first in distance. Requiring reciprocal pairs on every ICP iteration shifted the nominal fits toward the proxy, leaving roughly 7.5 and 10.4 cm of discrepancy. With a +50 cm seed the reciprocal fit for 144–221 returned −15.81 cm. A global switch to reciprocal ICP would need further evidence.
* **Normals.** This [transfer matcher](../slam/transfer_loops.py) uses point-to-point ICP. Normals enter the subsequent [directional weighting](../slam/observability.py). At 8, 12 and 20 neighbors, the vertical gain was 0.718, 0.715 and 0.689 on 140–219. For 144–221 it was 0.615, 0.563 and 0.404. A larger neighborhood can move a proposal below 0.50. Local sensitivity alone cannot certify an unbiased height.
* **Repeated structure.** Across the original three heading hypotheses, the strongest alternative XY grid peak at least 2 m from the winner had 202/252 and 121/179 coincident occupied cells. In the reserved height votes, competing modes at least 20 cm away had 24/261 and 22/143 votes. This finds some competing planar alignments and one dominant height mode. It does not identify a repeating physical structure or establish a unique cause.

[Inspect all 30 fits](../results/slam/height/diagnosis.csv) · [Rebuild the analysis](../slam/height_diagnosis.py)

## How the check works

1. Deskew a time-tagged sweep using the original FAST-LIO2 estimate. Keep the existing 0.6 m voxel representatives for ICP. Reserve every other return index. Duplicate coordinates can occur across returns.
2. Level both reserved sets with estimated tilt. Keep points whose local neighborhoods look nearly horizontal. Use the tested odometry chain's XY displacement and yaw to associate mutual nearest XY neighbors within 30 cm.
3. Find the strongest vertical difference band and take its median. Require at least 30 votes and a 1.25× lead over the strongest separated competitor. The fitted ICP height and the predicted relative height play no part in selecting the peak.
4. Require agreement with ICP within 8 cm before the proposal can support a later vertical insertion. Check the current proposal as well. The original horizontal route still works independently. An accepted transform retains its original ICP value and weight.

The check is separate from ICP but uses the same LiDAR, timing, motion compensation, attitude and planar pose estimates. The odometry front end can also use those returns. Correlated errors remain possible. Points on sloped terrain or sparse surfaces can fail to supply enough horizontal support.

## Evaluation design

All policies replay the same delayed proposals. The solver sees a prefix at each release. Corrections are limited to 5 cm and 0.25° per keyframe. Later solves cannot rewrite previously emitted positions. The score is a **3D position RMSE** after one rigid alignment per trajectory using the matched prism samples. It is neither altitude-only error nor a measure of onboard latency.

| Policy | What changes |
|---|---|
| pair | Horizontal consensus with nominal weights, the baseline |
| pair_full | Same decisions with full 4×4 weights |
| full | Previous vertical branch with full weights |
| current | Check only the current vertical candidate, retaining the old history |
| verified | Require both vertical proposals to pass |

The recorded case uses the stored odometry. Unit adds a time-linear endpoint offset of (0.50, 0.25, 0.05) m and 0.02 rad in yaw. The two height ramps add ±0.50 m in Z. Five more cases change the size, direction or timing of the mixed offset. These interventions happen **after** scan matching. The votes use the perturbed XY and heading. The study tests graph decisions under controlled drift, with the original deskew and ICP fits held fixed.

The same data back all nine cases for each flight. The three development recordings informed the design. Only one flight was held out for this check. The results do not establish generalization to another sensor, environment or live control system.
