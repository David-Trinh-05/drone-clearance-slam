# Which requests get faster with iSAM2?

On 45 replay scenarios, the P95 round trip for **adding a loop** fell from **25.64 ms to 8.29 ms**. On frames without a loop insertion it went up from **0.58 ms to 0.96 ms**. The two workloads have very different costs. I report them separately so the trade-off is visible.

[Launch either solver](../../../ros2/#choose-a-solver-and-worker-count) · [Per-run measurements and percentiles](summary.csv) · [Incremental errors](isam2.csv) · [Reference errors](../replay.csv)

![Three cumulative service latency distributions for the scan node, frames with a loop insertion and frames without one](../../../media/performance.png)

## Graph service

Every pass starts a fresh C++ node and resets it between the five flights and nine conditions. The client sends one keyframe at a time. The [admission rules](../../../ros2/clearance_slam/src/backend.cpp) are identical. The solver sees only the graph prefix available at the release frame. Each pass contained 13,149 requests, 8,163 proposals and 1,298 accepted loops. Of the accepted loops, 222 used the additional vertical branch.

| Solver | All P95 (ms) | Insert P95 (ms) | Other P95 (ms) | Sum of requests (s) | Graph CPU (s) | Peak RSS (MiB) |
|---|---:|---:|---:|---:|---:|---:|
| Batch | 12.92 | 25.64 | 0.58 | 21.79 | 18.39 | 37.02 |
| iSAM2 | 4.07 | 8.29 | 0.96 | 11.21 | 7.33 | 38.23 |

Values are medians of three per-pass statistics, in the order batch, iSAM2, iSAM2, batch, batch, iSAM2. Batch solves the full prefix with Levenberg–Marquardt only after an insertion. [Incremental mode](../../../ros2/clearance_slam/src/solve.cpp) adds an odometry factor on **every** keyframe. It retains a Bayes tree, seeds the next pose from the last estimate and uses QR with a 0.001 relinearization threshold. An accepted loop adds a switchable factor with two extra update passes. Stable symbolic switch keys keep future pose IDs distinct.

Both paths retain full directional weights and the same 5 cm and 0.25° step limits. The incremental estimate replaces the output target only on insertion. Invalid requests leave the last committed frame intact. If an update throws, the backend discards the tree. The next request reconstructs it by replaying committed measurements in release order. This recovery path can take longer than an ordinary update.

**Accuracy.** The [client](../../../slam/ros_replay.py) checks every decision, supporting query, insertion count, output frame, stamp and map transform. For iSAM2 I allowed increases up to 1 mm in position RMSE and 2 mm in position P95 per scenario. The largest increases were **0.036 mm** in RMSE on sbs_02 late drift and **0.199 mm** in P95 on eee_03 lateral drift. The largest absolute RMSE change was a 0.208 mm decrease on sbs_01 downward drift. All comparisons use the same rigid alignment and Leica coverage as the [earlier study](../../../docs/adaptive.md). These are engineering tolerances for this replay.

## LiDAR service

The original SBS 01 recording has 331 keyframes and 3,300,252 returns. Each of six passes sent the same deskewed clouds and odometry, with the original fallback for nine sweeps lacking motion coverage. All passes matched the [331-row log](../sbs_01.csv) byte for byte, including the 205 proposals and zero insertions. This comparison isolates front-end changes using the default batch backend.

| Configuration | Pass 1 P95 (ms) | Pass 2 P95 (ms) | Mean of P95s (ms) | Mean peak RSS (MiB) | Mean scan CPU (s) |
|---|---:|---:|---:|---:|---:|
| P6 | 466.35 | 487.98 | 477.16 | 252.19 | 90.88 |
| P7 · one worker | 470.21 | 481.62 | 475.91 | 187.23 | 91.67 |
| P7 · four workers | 290.91 | 300.36 | 295.64 | 208.19 | 103.15 |

I ran the [P6 baseline](https://github.com/David-Trinh-05/drone-clearance-slam/tree/2662b40b5b714c59c71017f2aaaf976cdb9bcc65/ros2), the new serial implementation and four workers, then reversed the order. P7 stores a ring key and FFT per frame and recomputes similarities only for the shortlist. After each request it releases temporary neighbourhood caches. The serial pass shows the combined effect of those changes. In the four-worker path, independent neighbour registrations run concurrently. The main callback joins all four before evaluating consensus in the original order. Graph updates remain serialized.

The parallel path spends more aggregate CPU time to reduce wall time. The serial option is useful under memory pressure. Both versions retain frame history, so the observed peak does not predict memory use on longer missions.

## What the timer includes

I used ROS 2 Jazzy, Ubuntu 24.04, Release builds and an Intel Core i7-13700H. Both clients use a monotonic clock and one outstanding request. Timing starts after message construction and ends at the local service response. It includes client scheduling, serialization, transport and node work. Scan timing excludes disk reads, upstream odometry, motion compensation and waiting for two future keyframes. Graph timing excludes LiDAR processing. The two distributions cannot be added to estimate a flight deadline.

The [Linux counters](../../../slam/ros_metrics.py) capture peak resident memory for the individual server process and accumulated CPU since service discovery, sampled outside each timer. The scan client samples the Python node after every response. The graph client samples the C++ node after each scenario. The first request is included. Scan runs used logical CPUs 0,2,4,6,8 and graph runs 10,12,14 with OpenBLAS and OpenMP set to one thread. Some graph, scan and build jobs overlapped on this shared laptop. CPU affinity limits placement but does not isolate thermal or memory effects. Two scan passes and three graph passes provide a local comparison. No onboard or hard real-time claim follows.

## Recheck without ROS

In a Python environment with NumPy and SciPy, from the repository root, run the following.

~~~bash
python3 -m slam.ros_performance results_local/report
python3 -m unittest slam.test_ros_performance -v
~~~

The [audit](../../../slam/ros_performance.py) reads the twelve compressed CSVs, verifies the event timeline and reconstructs the summary. Files batch1 through batch3 and isam21 through isam23 store round trips in nanoseconds. The six scan files store milliseconds. In the summary, selected means accepted loop on the graph path and available proposal on the scan path. The CPU column is cumulative seconds for a process, and raw memory counts use KiB. To generate the figure, install matplotlib and run **python3 -m slam.plot_ros_performance**.

## Rerun on another machine

Build the current package using the [Jazzy instructions](../../../ros2/). Obtain [the timed SBS 01 returns](../#reproduce-the-scan-test). In a fresh Jazzy shell with no project overlays, prepare a separate baseline install and run the [benchmark](../../../ros2/benchmark.sh). The script uses sequential passes and inherits the host's CPU affinity. Latency and memory will vary. Use a new output directory.

~~~bash
source /opt/ros/jazzy/setup.bash
base="$PWD/results_local/p6"
mkdir -p "$base/src" "$base/ws"
git archive 2662b40b5b714c59c71017f2aaaf976cdb9bcc65 ros2 slam \
  results/slam/calibration/model.json results/slam/place/calibration.json | tar -x -C "$base/src"
(cd "$base/ws" && CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build \
  --base-paths "$base/src/ros2" --cmake-args -DCMAKE_BUILD_TYPE=Release)
bash ros2/benchmark.sh results_local/sweeps/sbs_01.npz "$base/ws/install" \
  results_local/ros2/install results_local/p7
~~~

[NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/) by Nguyen and colleagues supplied the flight recordings. The [derived replay data](../), timing tables and figure retain [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). Changes include scan selection, perturbation, replay, profiling and plotting. Software uses the [repository license](../../../LICENSE).
