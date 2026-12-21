# Can nearby LiDAR scans expose a bad loop before optimization?

On KITTI 07 a single shifted loop [retained 98.8% of its switch weight](yaw-calibration.md). I tested whether the scans just before and after each endpoint would support the same alignment. This check caught all 40 injected 2 m shifts on KITTI 05 and 07 and kept all five original loops. **A convincing local fit can still link two different places.** One deliberately retrieved pair passed even though the reference placed the relative translation 150.55 m away from the proposal.

[Protocol and implementation frozen before evaluation](https://github.com/David-Trinh-05/drone-clearance-slam/tree/9f70d7c23a04b52f869f502d61eec83823f04db0/docs/geometry-protocol.md) · [Verifier](../slam/geometric_gate.py) · [Data](../results/slam/geometry/) · [Replay](#reproduce)

![KITTI 07 upright surfaces disagree under a biased loop but coincide at a distant lookalike. The error curve shows the cost of rejecting small shifts.](../media/geometry-gate.png)

Each colour shows two neighbouring scans projected into the first endpoint's horizontal plane. Both views use the proposed transform before the probe. The plot on the right averages eight bearings at each nonzero shift. [Plot source](../slam/plot_geometry.py) · [KITTI attribution and licence](../results/slam/geometry/README.md)

## Two proposals, opposite outcomes

**2–107, a 2 m offset at 225°.** The original pair still has 50.0% bidirectional coverage and the neighbouring maps have 68.2%. Both pass a 40% overlap test. A point-to-plane probe on the neighbouring scans moves 0.836 m, above the 0.30 m limit. The unmodified proposal needs only 0.033 m. Rejecting the biased factor reduces trajectory RMSE from **0.8205 to 0.4187 m**. The clean loop achieves 0.3275 m. Removing the only loop leaves raw odometry, so part of the original correction is lost. [Checks](../results/slam/geometry/kitti07-checks.csv) · [Paired solves](../results/slam/geometry/kitti07-solves.csv)

**66–92, two similar intersections.** I deliberately bypassed the normal proximity search and initialized translation at zero. The ICP registration passes, neighbouring coverage reaches 69.4% and the probe moves just 0.026 m. Yet the relative translation error is 150.55 m. Local geometry confirms a plausible alignment without identifying the place. This pair would fail the original 8 m search radius. It was never inserted into the primary graphs. [Candidate audit](../results/slam/geometry/candidates.csv)

## What the verifier sees

1. Start with the measured 4-DoF loop (xyz and yaw). Build disjoint local maps from keyframes i−1, i+1 and j−1, j+1 using estimated tilt and local odometry. The two registration scans are excluded. This still shares odometry errors with the proposal.
2. Require coverage in both directions. Probe alignment with Huber-weighted point-to-plane ICP. Check correspondence count, conditioning, convergence and change from the original measurement. [All thresholds](geometry-protocol.md) were fixed after exploring KITTI 06. I already knew the backend failures on 05 and 07 from the earlier study.
3. Keep the original factor or omit it. Only the scorer uses reference poses. The offline verifier waits one more keyframe (about one second) and rejects incomplete neighbourhoods. No flight control code changed.

## Paired graph experiment

I reused the [motion-dependent yaw weights](yaw-calibration.md), original odometry and GTSAM batch QR. Each test changes one edge. Five loops × (four translations × eight directions + six yaw offsets) gives 190 faults. Two unmodified graphs bring the total to 192 cases. Three insertion policies and two robust backends give **1,152 solves**. The five individual clean checks bring the measurement count to 195. Repeated changes to the same five edges are correlated.

The table reports mean / maximum position ATE RMSE in metres after rigid alignment, for 2 m faults. The center-only recheck keeps every 2 m fault and matches the unchanged result. The [summary](../results/slam/geometry/summary.csv) includes one-second relative pose error and paired improvements.

| Sequence | Backend | Cases | Unchanged or center overlap | Adjacent scans |
|---|---|---:|---:|---:|
| 05 | Switchable constraints | 32 | 1.4962 / 1.7824 | 1.4880 / 1.5207 |
| 07 | Switchable constraints | 8 | 0.6818 / 0.8205 | 0.4187 / 0.4187 |
| 05 | Dynamic covariance scaling | 32 | 1.4881 / 1.5267 | 1.4880 / 1.5207 |
| 07 | Dynamic covariance scaling | 8 | 0.4822 / 0.7856 | 0.4187 / 0.4187 |

**The trade-off matters.** On 05 the primary switch result improves in 17 of 32 cases and worsens in 15. On 07 with 0.50 m shifts the mean rises from 0.3581 to 0.4187 m. The verifier rejects 3/40, 40/40, 40/40 and 40/40 shifts at 0.25, 0.50, 1 and 2 m respectively. It rejects 5/10, 10/10 and 9/10 yaw changes at 2°, 5° and 10°. The −10° change on 05 edge 69–144 survives.

## Are accepted registrations actually correct?

I scored the projected relative pose against the reference using limits of 0.50 m and 3° together. The injected amount and the final measurement error can differ. Of 195 grid measurements the verifier kept 47 of 74 within tolerance and one of 121 outside it.

The separate [candidate generator](../slam/geometry_candidates.py) took the closest eligible previous frame before cooldown and count limits. For a second set it retrieved a similar radial-height histogram at least 30 m away every fourth query, keeping the odometry rotation and resetting translation. The original ICP stage rejected 66 of 90 forced distant proposals. Counts below apply **only to registrations passing ICP**.

| Search | Proposed | Passed ICP | Accurate kept | Accurate rejected | Inaccurate kept | Inaccurate rejected |
|---|---:|---:|---:|---:|---:|---:|
| Nearby | 54 | 54 | 44 | 4 | 4 | 2 |
| Forced distant | 90 | 24 | 0 | 0 | 6 | 18 |

All four accurate rejections lack a neighbour at a recording boundary on 07. The six distant mistakes measure vulnerability to forced lookalikes. Their frequency cannot estimate a deployment false-positive rate.

**Exploratory follow-up.** After inspecting the misses I added a separate [upright surface check](../slam/geometry_structure.py). It requires at least 80 planar samples per side with absolute vertical normal component ≤ 0.5. At least 40% must match within 0.9 m and 30° of unsigned normal orientation in each direction. It blocks five of the six distant misses and the −10° grid miss. The nearby counts stay unchanged. The 66–92 pair still passes with 45.9% support. This follow-up used the evaluation data and contributes to neither the graph table nor the frozen decision. [Breakdown by route](../results/slam/geometry/confusion.csv)

## Decision and cost

Both routes meet the [predefined criteria](../results/slam/geometry/decision.json) for further offline testing. I would keep the proximity check and seek independent place evidence before relaxing it. Transfer to UAV motion and real-time operation remain open.

On an i7-13700H, 135 cold-map checks took 38.9 ms median and 50.4 ms p95 wall time with one numerical thread. Three passes cover the five original and 40 large-shift measurements. Timings include local map construction from in-memory points and verification. They exclude scan acquisition, waiting for a neighbour, original ICP and graph optimization. [Samples](../results/slam/geometry/timing.csv)

## Reproduce

From the repository root use the [native build and Python environment](yaw-replay.md#offline-regression-checks). These eight checks replay all 195 measurements from compact scans, exercise invalid inputs and missing context, and compare the archived translation controls and faults with the previous study. Plotting requires Matplotlib.

```bash
python -m unittest slam.test_geometry_gate -v
python -m slam.plot_geometry
python -m slam.geometry_timing results_local/geometry-timing.csv
```

Follow the [reference download and extraction steps](yaw-replay.md#refit-and-re-score-without-lidar-downloads) through the two KITTI ZIP extractions to set DATA. Run the following from the same shell with a fresh output directory.

```bash
bash slam/replay_geometry.sh "$DATA" results_local/geometry
diff -u results/slam/geometry/decision.json results_local/geometry/decision.json
```

This recalculates the 195 checks, 1,152 solves, summary and decision. It copies the archived candidate and surface tables for the additional confusion counts. For the full audit use the complete processed keyframe caches as a third argument. To build them from raw scans use [the original scan setup](yaw-replay.md) and KISS-ICP 1.3.0.

```bash
mkdir -p results_local/full-scans
for id in 05 07; do
  python -m slam.transfer_data "$DATA" "kitti$id" "results_local/full-scans/kitti$id.npz"
done
bash slam/replay_geometry.sh "$DATA" results_local/geometry-full results_local/full-scans
```

The verifier checks timestamps and estimated poses against the frozen graphs (absolute tolerance 1e−8 for poses). A different odometry run may produce incompatible poses. Do not mix changed caches with the archived graphs. My repeated run with identical caches reproduced eight CSVs and the decision JSON byte for byte. Timing is a separate measurement.
