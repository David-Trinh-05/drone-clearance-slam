# Earlier loop correction on a held-out drone flight

On a flight inside Nanyang Auditorium with **synthetic odometry drift**, the first correction arrived **89 seconds earlier**. Position RMSE on poses emitted during replay fell from **14.56 to 11.98 cm**. The new rule accepted 32 of 212 verified loops. When I replayed the original odometry it accepted none, preserving 7.13 cm RMSE.

[Protocol frozen before scoring](https://github.com/David-Trinh-05/drone-clearance-slam/blob/e0d46b887537bd4352238b5a97f723d22cfad682/docs/bounded-protocol.md) · [Code](../slam/bounded.py) · [Replay instructions](../results/slam/bounded/) · [Frame log](../results/slam/bounded/trace.csv)

![Emitted position RMSE and peak correction step across two development flights and one held-out flight](../media/bounded.png)

## Held-out result on nya_01

I chose the thresholds on two EEE recordings and froze them before scoring this [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/) recording. The unit perturbation ramps from zero to (0.50, 0.25, 0.05) m and 0.02 rad over the odometry chain. All numbers below are in centimetres except the first insertion time.

| Admission and output | Original RMSE | Unit RMSE | Unit p95 | First insertion under unit drift | Largest unit correction |
|---|---:|---:|---:|---:|---:|
| Odometry only | 7.13 | 17.36 | 32.25 | — | 0 |
| Always | 15.97 | 16.08 | 27.46 | 38 s | 18.74 |
| Always + limit | 15.78 | 15.91 | 26.79 | 38 s | 5.00 |
| Previous triple | 7.13 | 14.56 | 26.37 | 360 s | 35.82 |
| Triple + limit | 7.13 | 14.78 | 27.46 | 360 s | 5.00 |
| Pair | 7.13 | 11.97 | 20.45 | 271 s | 25.66 |
| **Pair + limit** | **7.13** | **11.98** | **20.10** | **271 s** | **5.00** |

The combined policy [passed the predefined checks](../results/slam/bounded/decision.json). It reduced RMSE by 17.8% against the old immediate triple and also beat always-on under unit drift. After the first correction, 105 of 326 scorable frames remained, up from 26. The first 271 seconds still relied on odometry.

**The gain came from changing which loops enter the graph.** With pair admission fixed, the limiter increased RMSE by just 0.038 mm while reducing the maximum position adjustment from 25.66 to 5 cm. This tiny error difference has no practical significance here. The largest immediate pair yaw adjustment was 0.089°, already below the 0.25° limit.

## Recording coverage

The 1× ROS 2 replay of 3,950 horizontal LiDAR scans and 153,239 IMU messages yielded [3,268 FAST-LIO2 estimates](../results/odometry/nya_01.json). There were 119 odometry intervals over 250 ms. The longest lasted 4.19 s near startup. I sample every tenth scan and reject scan ends without adequate interpolation coverage. The first two retained keyframes are 16.00 s apart. A per-keyframe cap gives no guarantee about wall-clock continuity.

Of 328 retained keyframes, 318 had sufficient within-sweep coverage for motion compensation and 326 had usable Leica reference. The front end selected 272 of 324 queries for registration and verified 212. The full-rate report and the graph table evaluate different timestamps. [Frame coverage](../results/slam/bounded/nya_01-frames.csv) · [Registrations](../results/slam/bounded/nya_01.csv)

## Why the two runs on the same graph matter

The [previous test](loop-activation.md) showed that a better final map could hide poor positions during flight. This time every graph publishes only its newest pose at each release. Once emitted, a position stays fixed. A future optimization can change the graph's history, but cannot change that output.

At query j the front end still needs two more keyframes to verify a match. At release the [pair rule](../slam/bounded.py) checks whether the relative measurement disagrees with odometry by at least 15 cm horizontally, with a revisit at least 20 seconds old. It looks back 12 seconds for one other eligible correction. The two must agree within 12 cm in 3D and 2° in yaw. Four distinct scans and time separation are required. The graph receives only the current loop.

Each accepted loop triggers a GTSAM prefix solve. I use its latest pose in two ways.

1. **Immediate** takes the entire correction.
2. **Bounded** advances both the previous output and the latest graph target with each new odometry increment. A fresh solve replaces the target. I limit the extra translation toward it to a 5 cm vector and the wrapped yaw change to 0.25° per keyframe. Any remaining correction carries into the next step. The output never feeds back into the graph.

The difference within one rule isolates the limiter. The pair and triple rules differ in thresholds, support count and minimum age, so their contrast measures the whole admission change.

## How the rule was selected

I examined [17 settings](../results/slam/bounded/development.csv) on two familiar EEE flights. Several large corrections on the original eee_02 recording were almost entirely vertical. For example, query 99 and anchor 69 gave about 26 cm in z but only 3 cm horizontally. Requiring horizontal disagreement eliminated this trigger. On both recorded development flights the selected pair rule left odometry untouched.

| Unit drift on development data | First release, triple → pair | Triple | Triple + limit | Pair | Pair + limit | Always | Always + limit |
|---|---:|---:|---:|---:|---:|---:|---:|
| eee_02 | 261 → 173 s | 13.61 | 13.36 | 10.57 | **10.49** | 11.11 | 10.74 |
| eee_03 | 162 → 82 s | 17.89 | 18.15 | 12.04 | **11.93** | 12.71 | 12.19 |

Values are emitted position RMSE in centimetres. On eee_03 the earlier rule left 89 of 142 scored frames at or after the first correction, up from 17. In both development runs most of the gain came from changing admission. Applying the limit alone to the old rule slightly worsened eee_03. A smaller correction step and a smaller position error are different outcomes.

## Stress tests and limits

* **Blind spot in altitude.** With an extra 50 cm of vertical drift alone, the pair gate inserted nothing on either EEE flight. Errors stayed at 14.26 and 16.71 cm. Always-on with the same limit achieved 9.91 and 12.42 cm.
* **Different directions.** On eee_03 with reversed drift the bounded pair scored 13.71 cm against 13.06 cm for the old immediate triple. The unit perturbation strongly favors horizontal correction.
* **False agreement.** A [stationary synthetic test](../slam/test_bounded.py) feeds two wrong matches that suggest the same 50 cm shift. The second passes. A step bound allows errors to accumulate over multiple frames.
* **Evaluation boundary.** The same delayed search and deskewed registrations are reused across drift profiles. Artificial drift affects only downstream odometry and graph input. Reference positions enter after emission. Each trajectory is aligned once to the available Leica prism positions with a rigid transform. This is an offline relative comparison with instantaneous solves and variable keyframe intervals. No live ROS or PX4 control path changed.

On **nya_01 with vertical drift alone**, the pair gate again accepted zero loops and scored 15.59 cm against 14.51 cm for the old triple. [All 168 scores](../results/slam/bounded/scores.csv) include this failure. One independent recording cannot establish generalization to other platforms or sites.

**Decision.** Keep this as an offline option. Test vertical evidence separately and measure correction timing before considering use in a controller.
