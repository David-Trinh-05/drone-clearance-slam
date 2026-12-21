# Can LiDAR recognize a street when the car comes back the other way?

On two new KITTI drives my Scan Context implementation ranked a correct location first on **37 of 41 revisits**, up from 19 with a radial histogram. But a score cutoff calibrated on another drive accepted **117 wrong locations** alongside 29 correct ones. I would use the ranking to suggest candidates and keep automatic loop insertion disabled.

[Protocol frozen before transfer](https://github.com/David-Trinh-05/drone-clearance-slam/blob/49569ea24db81664a733c4cd394049e7e2dd627e/docs/place-protocol.md) · [Retrieval code](../slam/place_index.py) · [Data and definitions](../results/slam/place/) · [Replay](#reproduce)

![Two aligned LiDAR height images and their reference paths. A 150 m mismatch scores higher than a correct reverse revisit.](../media/place-recognition.png)

Each row shows one historical scan, the current scan after yaw alignment, and the reference path up to that query. The map is used only for scoring and illustration. [Plot code](../slam/plot_place.py) · [KITTI attribution](../results/slam/place/README.md)

## Candidate search without a pose prior

The [previous verifier](temporal-verification.md) checked proposed loops. Here the software has to **find** a previous observation among all scans at least 20 seconds old in the same drive. No odometry, spatial prefilter, future scans or reference poses enter the search. Every tenth Velodyne frame supplies one keyframe. This gives 1,522 keyframes across six drives. After excluding queries without eligible history, 1,402 remain.

I implemented a variant of [Scan Context by Giseop Kim and Ayoung Kim, IROS 2018](https://github.com/gisbi-kim/scancontext_tro). Each 20 × 60 polar image stores maximum shifted height in 4 m rings and 6° sectors. Ring means shortlist up to 20 candidates. I compare normalized sector columns at every circular yaw shift using FFT correlations, dividing by the number of jointly occupied columns. The returned angle rotates the query into the historical frame. [Independent tests](../slam/test_place.py) compare the FFT to a direct implementation and check shift direction and wraparound.

The study uses 06 for calibration and 05, 07 and 00 for previously known failure cases. I fixed the method and cutoff before ranking 08 and 09. A place is correct if its reference LiDAR position is within 8 m of the query in 3D. At least one eligible location within that radius defines a revisit. Queries near each other share scans, so these counts are correlated.

## Does yaw alignment matter?

The table counts revisit queries with at least one correct result at rank 1 or within the first 5. No score cutoff is used here. [All routes and Recall@10](../results/slam/place/summary.csv)

| Ranking | 08 top 1 / 38 | 08 top 5 / 38 | 09 top 1 / 3 | 09 top 5 / 3 |
|---|---:|---:|---:|---:|
| Radial-height histogram | 17 | 29 | 2 | 2 |
| Ring means | 25 | 33 | 3 | 3 |
| Height image, fixed yaw, full history | 0 | 4 | 3 | 3 |
| Scan Context, shortlist of 20 | 34 | 37 | 3 | 3 |
| Scan Context, full history | 34 | 37 | 3 | 3 |

On 08, **31 of 34** correct first matches required an estimated rotation of at least 120° in magnitude. Median absolute yaw error was 1.50° on the 34 hits. Comparing the two full-history rows isolates the value of yaw search. The shortlist preserved top-1 and top-5 counts on these drives, though one 08 revisit had no correct candidate among the 20. The three revisits on 09 give little evidence on their own.

## Why the cutoff failed

The [calibration](../results/slam/place/calibration.json) selected 0.667460566 on route 06, maximizing correct acceptances subject to at least 95% precision and five hits. On transfer the fixed threshold lost eight correct top hits. It also accepted 117 queries where **no eligible reference was close enough**. Those queries are absent from the Recall@1 denominator. [Operating points](../results/slam/place/operating.csv)

| Route | Queries | Revisits | Accepted | Correct | Precision | Revisit recall after cutoff |
|---|---:|---:|---:|---:|---:|---:|
| 06 calibration | 91 | 28 | 24 | 24 | 100% | 85.7% |
| 08 transfer | 388 | 38 | 107 | 27 | 25.2% | 71.1% |
| 09 transfer | 140 | 3 | 39 | 2 | 5.1% | 66.7% |

The ranking criteria passed. Both precision criteria failed. The [recorded decision](../results/slam/place/decision.json) therefore rejects this operating point. These results apply to the sampled drives and the protocol above.

### Three known lookalikes

All three [distant pairs](../results/slam/place/aliases.csv) from earlier stress tests actually ranked first and exceeded the cutoff in this unrestricted search. On 07 query 92 chose 66. On 00 query 56 chose 12 and query 156 chose 58. In the last case a valid revisit existed at index 11, only 5.22 m away. The radial histogram found it. The shortlisted height images chose a location 150.43 m away with a score of 0.705. The true reverse revisit on 08 in the figure scores just 0.668.

**Exploratory follow-up.** After seeing these errors I required an accepted proposal at j−1 or j−2 to point to a different historical frame one to three indices away, with yaw within 18°. The [causal history check](../slam/place_history.py) removed all three known lookalikes. Across 08 and 09 it retained 22 correct and 19 wrong proposals (53.7% precision, 53.7% revisit recall). It sacrificed seven correct acceptances. This diagnostic uses the same transfer data, so it needs an independent test. It does not change the frozen decision.

## Place recognition versus pose accuracy

I ran 1,413 [point-to-point ICP registrations](../slam/place_registration.py) on 471 accepted pairs across six drives. Each pair starts once at identity, once at the estimated yaw, and once with a local XY occupancy correlation around that yaw. Final pose accuracy requires the original 40% overlap test plus at most 0.50 m relative translation error and 3° wrapped yaw error. The last two checks use reference poses solely for evaluation.

| Seed on 08 and 09 | Proposals | Passed ICP | Wrong locations passing | Accurate poses |
|---|---:|---:|---:|---:|
| Identity | 146 | 82 | 76 | 0 |
| Retrieved yaw | 146 | 115 | 86 | 3 |
| Yaw + XY grid | 146 | 117 | 88 | 4 |

On 08 pair 76–145, the absolute translation errors were 2.66, 0.66 and 0.34 m respectively. All four accurate grid-seeded poses on transfer came from consecutive queries 142–145. The extra initialization helped there, but also let more incorrect locations through the overlap test. [Per-attempt measurements](../results/slam/place/registration.csv)

## Query cost and scope

On an i7-13700H with one numerical thread the median search took 0.139 ms with the shortlist and 0.444 ms with full circular search. The respective p95 values were 0.287 and 1.526 ms. Building both descriptors and the query spectrum took 0.953 ms median. These [samples](../results/slam/place/timing.csv) use resident arrays and at most a few hundred candidates. They exclude raw scan preprocessing, file access and ICP. No flight stack, graph factors or hardware behavior changed.

## Reproduce

Run in the repository root with Python 3.12, NumPy 1.26.4 and SciPy 1.11.4. The included features suffice for all rankings and the cutoff audit. The eight tests also run three ICP seeds on each of the four illustrated and regression pairs.

```bash
python -m unittest slam.test_place -v
mkdir -p results_local
bash slam/replay_place.sh results_local/place-grid
```

The default replay uses archived ICP measurements. To regenerate all 1,413 registrations from the sampled scans as well, follow the [full replay instructions](../results/slam/place/README.md#full-replay). The replay script compares seven CSVs and the decision JSON byte for byte. Small numerical differences are possible on other platforms.
