# Can a loop decision arrive one keyframe sooner?

On NTU VIRAL SBS 01, the adaptive verifier released **150 of 205 proposals one keyframe earlier**. It retained all 205 pairs. Across 195 pairs shared by all four policies, P95 query-to-reply time fell from **3.22 to 2.26 seconds** (29.8%). Earlier evidence availability explains the gain. Service P95 across 331 requests actually rose from 234 to 237 ms in these runs.

[Run on ROS 2 Jazzy](../../../ros2/#choose-a-verification-window) · [Timing](timing.csv) · [Matched pairs](pairs.csv) · [Trajectory scores](scores.csv) · [KITTI grid](grid.csv)

![Decision time on shared SBS 01 proposals and position errors on separate vertical-drift runs](../../../media/early-release.png)

## How the verifier decides

A loop query at frame j has four possible supporting observations at offsets −2, −1, +1 and +2. Each must meet the existing surface coverage and motion checks. The [scan node](../../../ros2/clearance_slam/scripts/scan_node.py) still checks the central registration against neighbouring geometry. For the standard map this already requires j + 1.

| Policy | Observation rule | Pairs | P95 on common pairs | Pairs lost vs fixed |
|---|---|---:|---:|---:|
| Fixed | Wait for both future scans, require three of four votes | 205 | 3.22 s | 0 |
| Past | Require both earlier votes and use a query map built from j − 2 and j − 1 | 197 | 0.24 s | 8 |
| Strict | Require all three votes available at j + 1 | 196 | 2.13 s | 9 |
| Adaptive | Decide at j + 1 when the last vote cannot change the verdict | 205 | 2.26 s | 0 |

With three yes votes the proposal passes. With zero or one yes vote it fails. Only a two-to-one split needs the fourth observation. The [scheduler](../../../slam/temporal_gate.py) gives an unresolved older query the single graph slot first. If that query passes, the next one waits for its full window. This explains why 55 adaptive proposals arrived at j + 2 even though only nine fixed proposals were absent in strict mode. At shutdown, queries without sufficient context remain unresolved.

The [C++ graph](../../../ros2/clearance_slam/src/backend.cpp) validates the configured delay and monotonically increasing query IDs. The 12-second peer history uses the actual release time. [iSAM2](../../../ros2/clearance_slam/src/solve.cpp) stores each edge's release index for incremental updates and rollback recovery. Different release stamps can change peer expiry and output poses even when the verification rule agrees. **Fixed remains the default** for reproducing earlier experiments.

## Does the trajectory change?

The original recording yielded no insertions under any policy. Each trajectory had an aligned position RMSE of 8.90 cm. In a separate positive control, I added an upward ramp reaching 50 cm to saved odometry after motion compensation. I scored all 267 Leica-covered keyframes with a rigid alignment and the original prism offset.

| Policy | Proposals | Insertions | RMSE (cm) | Position P95 (cm) |
|---|---:|---:|---:|---:|
| Fixed | 205 | 12 | 10.18 | 15.82 |
| Past | 197 | 10 | 10.26 | 15.88 |
| Strict | 196 | 10 | 10.25 | 15.88 |
| Adaptive | 205 | 12 | 10.22 | 15.86 |

Adaptive preserved all 12 insertion decisions. The first, for pair 96 → 168, arrived at frame 169 instead of 170. The RMSE increased by **0.41 mm** using unrounded values. Releasing a loop earlier changes the graph prefix and when bounded corrections affect the output. The past-only and strict alternatives each lost two insertions. This is one flight with a synthetic perturbation.

## What does the shorter window miss?

I replayed the [earlier KITTI stress grid](../../slam/temporal/) on sequences 00, 05 and 07. A measurement counts as accurate if its translation error is at most 0.50 m and its yaw error is at most 3°. The [replay](../../../slam/early_grid.py) recomputes registrations, slices the available votes for each policy and rebuilds the query map for past-only verification. Ground-truth labels are used only for evaluation. Here each check is independent, with no graph scheduling or peer test.

| Policy | Accurate retained / 104 | Inaccurate retained / 247 |
|---|---:|---:|
| Fixed | 56 | 19 |
| Past | 48 | 19 |
| Strict | 49 | 18 |
| Adaptive | 56 | 19 |

Adaptive deferred eight of 351 checks and reproduced all 351 fixed verdicts. Both kept 19 inaccurate measurements. The grid includes repeated perturbations of a small set of edges. These counts describe front-end verification on a constructed test set. They cannot estimate a false loop insertion rate in flight.

## Measurement limits

I used ROS 2 Jazzy, a local i7-13700H laptop, four registration workers per scan node and the batch graph solver. Each policy ran once per condition. The four clients ran concurrently in separate ROS domains on a shared host. Build and evaluation tasks overlapped some requests. Small service-time differences are sensitive to load.

The recorded runs used the [paced clock](../latency/) at 1×. Each age runs from scheduled query release to receipt of the graph decision, including queue delay, preparation and both ROS services. All 330 next-frame deadlines were met in each run. The comparison uses the intersection of anchor-query pairs to avoid rewarding methods for dropping difficult queries. The [full table](timing.csv) also gives P95 on each policy's own proposals. The vertical controls were unpaced and are excluded from timing. No onboard sensor, raw odometry estimation or flight control timing is included.

## Reproduce

From the repository root with NumPy and SciPy, rebuild the tables from the saved clocks and emitted poses. The grid uses compact scans in this repository. Matplotlib is needed only for the figure.

~~~bash
python3 -m slam.early_report results_local/early
python3 -m slam.early_grid results_local/early
python3 -m unittest slam.test_early -v
python3 -m slam.plot_early
~~~

For new measurements, [build the overlay](../../../ros2/) and [prepare the timed scans](../#reproduce-the-scan-test). The runner executes the four policies sequentially to reduce resource contention. Use a fresh output directory. Timings depend on the host.

~~~bash
source /opt/ros/jazzy/setup.bash
source results_local/ros2/install/setup.bash
bash ros2/early.sh results_local/sweeps/sbs_01.npz results_local/new-early
~~~

The [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/) flight by Thien-Minh Nguyen and colleagues supplied the scans, odometry inputs and reference trajectory. Derived pose, timing, comparison and plot data retain [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). The separately released [measurement grid](grid.csv) and [counts](counts.csv) derive from [KITTI odometry](https://www.cvlibs.net/datasets/kitti/eval_odometry.php) by Andreas Geiger, Philip Lenz and Raquel Urtasun, with sampling, perturbation and verification under [CC BY-NC-SA 3.0](https://creativecommons.org/licenses/by-nc-sa/3.0/). Software uses the [project license](../../../LICENSE).
