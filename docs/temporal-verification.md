# Can four LiDAR scans distinguish similar intersections?

The temporal check rejected a known false match on KITTI 07. On a new recording, KITTI 00, it reduced inaccurate acceptances from **44 to 34** among 67 registrations while retaining all seven accurate ones. **Two distant lookalikes still passed**, each with over 150 m of relative translation error. I would keep the original proximity search and use this verifier for offline analysis.

[Reproduce](temporal-replay.md) · [Decision criteria](temporal-protocol.md) · [Measurements](../results/slam/temporal/) · [Verifier](../slam/temporal_gate.py) · [Tests](../slam/test_temporal_gate.py)

## Why the intersection passed once and failed later

[Earlier work](geometric-verification.md) accepted a forced association between KITTI 07 frames 66 and 92. The initial neighbourhoods had 69.4% bidirectional coverage. The reference translation error was 150.55 m. I asked whether the alignment would still hold as the car moved through the intersection.

![Four scan pairs from the false association lose support after the intersection. All four support the original loop.](../media/temporal-votes.png)

Both earlier queries support the false match, but the two later queries give just **28.3% and 26.6%** upright surface coverage. The gate requires three votes, so it drops this proposal. The original 2–107 loop receives four. The figure shows only a 50 m crop. Each score uses the available upright 3D samples before re-registration. [Raw values](../results/slam/temporal/kitti07-candidates.csv) · [Figure code](../slam/plot_temporal.py) · [KITTI attribution](../results/slam/temporal/README.md)

This was a known failure during development. The regular search would have excluded it by distance. I deliberately retrieved distant pairs to stress local geometry. Their error counts cannot predict how often the robot would encounter a false loop.

## What changed

For each ICP proposal, the previous [geometric verifier](../slam/geometric_gate.py) pools neighbouring frames into two local maps. The [temporal verifier](../slam/temporal_gate.py) keeps observations separate. It waits until j+2 and asks whether the proposed alignment predicts views of upright surfaces at j−2, j−1, j+1 and j+2. Tests cover the observation deadline, missing context, repeated offsets, sparse data in the original gate, nonzero tilt and full 3D rotation errors.

Let Pₜ map sensor coordinates into the odometry frame. Lift the level-frame measurement into the sensor transform Zᵢⱼ using the two estimated tilts. For each query q, predict its pose in the earlier traversal as Pᵢ Zᵢⱼ Pⱼ⁻¹ Pq. Choose the nearest anchor k within three frames of i and express the prediction in k.

```text
predicted(k ← q) = inverse(Pk) Pi Zij inverse(Pj) Pq
cycle error       = inverse(predicted) ICP(k ← q)
```

A coverage vote needs at least 30% upright surface agreement in both directions. A motion vote additionally needs a successful SE(3) registration with at most 0.35 m translation and 2° rotation in the cycle error. Each test requires three votes. ICP uses the prediction as its seed and different queries can choose the same anchor. The votes share odometry and are correlated. The graph receives the original edge unchanged or no edge.

I used 05 and 07 for development. A 40% threshold rejected a valid turn on 05, so I reduced it to 30%. I then fixed the [protocol and code](https://github.com/David-Trinh-05/drone-clearance-slam/tree/1e2827a12eeec72e812cb29bc3dff5f99abffd5a/docs/temporal-protocol.md) before evaluating 00. Reference poses are used only to label and score results. Accurate means both ≤ 0.50 m relative translation error and ≤ 3° wrapped yaw error.

## Regression on KITTI 05 and 07

Of 144 queries, 54 nearby and 24 forced distant registrations passed the original ICP check. The other 66 distant queries never produced a measurement. Among the 48 accurate nearby registrations, 43 have sufficient temporal context. The final gate kept **41/43 (95.35%)** with that context and **41/48 (85.42%)** counting boundaries.

| Policy | Accurate nearby kept / 48 | Inaccurate nearby kept / 6 | Forced distant kept / 24 |
|---|---:|---:|---:|
| ICP only | 48 | 6 | 24 |
| Geometry | 44 | 4 | 6 |
| Temporal coverage | 41 | 5 | 0 |
| Geometry + temporal | 41 | 4 | 0 |
| Geometry + temporal + motion | 41 | 4 | 0 |
| Previous exploratory upright test | 44 | 4 | 1 |

The last row is a diagnostic using the earlier [single-pair upright test](../slam/geometry_structure.py). The extra temporal test removes the last distant error at the cost of three correct nearby matches. One lacks j+2 and two fail coverage. Four inaccurate nearby matches survive every combined policy. [Per-route counts](../results/slam/temporal/confusion.csv)

The final policy keeps all five original graph edges and rejects 40/40 injected 2 m shifts, matching geometry alone. Temporal coverage by itself misses two of these shifts. The new gate also blocks the −10° fault at 69–144. It rejects five additional measurements within tolerance at ±2°. On 07 the mean switch-backend RMSE for those small yaw injections increases from 0.3729 to 0.4187 m because the only loop is removed. Motion changes just one grid decision beyond coverage and geometry on the two routes, at 58–134 with +2° yaw.

## What transferred to KITTI 00?

From 4,541 scans I obtained 455 keyframes. The nearby search returned 70 proposals, of which 52 passed initial ICP. Among 110 deliberately distant queries, 15 passed ICP. All 67 registrations had enough context. The first count below measures retention. The other two count mistakes, so smaller is better.

| Policy | Accurate nearby kept / 7 | Inaccurate nearby kept / 45 | Forced distant kept / 15 |
|---|---:|---:|---:|
| ICP only | 7 | 45 | 15 |
| Geometry | 7 | 40 | 4 |
| Temporal coverage | 7 | 40 | 3 |
| Geometry + temporal | 7 | 37 | 2 |
| Geometry + temporal + motion | 7 | 32 | 2 |
| Previous exploratory upright test | 7 | 38 | 2 |

**Motion vetoed five additional inaccurate nearby matches.** For example, pair 59–354 passed all four coverage votes and failed all four cycle checks. Reference translation error was 2.45 m. Even after these vetoes only 7 of the 39 retained nearby registrations met the reference tolerance. The 32 nearby misses had median translation error 0.86 m and maximum 3.45 m. Exceeding the tolerance can reflect an inaccurate transform at a genuine revisit.

**A stable match can still identify the wrong place.** On 12–56 the first three queries picked the same historical anchor. All four votes passed both checks despite 152.43 m of translation error. On 58–156 three votes passed with 151.31 m of error. These forced queries never entered the primary graph. [Inspect the 180 queries](../results/slam/temporal/kitti00-candidates.csv)

## Graph impact and cost

The graph experiment changes one measurement at a time on nine selected edges across three routes. Four offsets at eight bearings plus six yaw faults give 342 perturbations. Add three clean graph controls and run five policies with both switchable constraints and dynamic covariance scaling (DCS) for **3,450 solves**. All use batch QR, the [same yaw weights](yaw-calibration.md) and no extra drift. There are 351 individual checks including the nine originals. The original edges are ICP proposals. On 00 two of the four originals exceed the reference tolerance (245–340 and 242–336, with errors 0.923 and 0.804 m).

Position ATE RMSE in metres after rigid alignment, mean / maximum across 32 injected 2 m shifts on 00.

| Backend | Unfiltered | Geometry | Temporal | Both | Both + motion |
|---|---:|---:|---:|---:|---:|
| Switchable | 2.688 / 3.719 | 2.658 / 2.947 | 2.647 / 2.947 | 2.658 / 2.947 | 2.658 / 2.947 |
| DCS | 2.766 / 3.713 | 2.656 / 2.946 | 2.645 / 2.946 | 2.656 / 2.946 | 2.656 / 2.946 |

Geometry alone and the full policy both kept the nine original loops and blocked all 72 large translation faults across the three routes. Their trajectory errors for those faults match. Temporal coverage alone missed three shifts on 00 yet had slightly lower mean error. A direction of bias can partially compensate for other errors. The [paired results](../results/slam/temporal/summary.csv) include all sizes and one-second relative pose error.

On an i7-13700H with one numerical thread, the median / p95 additional computation on 27 original-edge checks was 35.7 / 68.7 ms for geometry, 129.3 / 269.6 ms for geometry plus voting and **392.0 / 617.2 ms** with motion confirmation. The full policy stops early on geometric rejection, giving 43.4 ms median over 216 checks with 2 m shifts. These [wall times](../results/slam/temporal/timing.csv) include cold map creation from memory, excluding initial registration, disk I/O and graph optimization. Waiting for j+2 adds a median 2.078 s of sensor time over eligible candidates.

## Decision

The [frozen rule](../results/slam/temporal/decision.json) passes on both splits. The gain comes from filtering additional candidate registrations, with no incremental 2 m trajectory improvement over geometry alone. Only seven eligible accurate pairs support the retention result on 00. The two surviving distant errors and the delay argue for testing independent place evidence before considering real-time deployment. No flight software changed.
