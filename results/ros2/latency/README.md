# How long does a loop decision take?

On SBS 01, **3.22 s** elapsed at P95 from the scheduled query to the reply carrying its decision. The ROS service itself took **239.37 ms** at P95 over all keyframes. The verifier waits for two more observations before deciding whether scans agree. That wait alone took **3.00 s** at P95 across the 205 proposals. The median of the 205 individual wait fractions was **90.5%**.

[Raw measurements](x1.csv) · [Summary](summary.csv) · [Replay client](../../../slam/ros_sweeps.py) · [Audit](../../../slam/ros_latency.py) · [Earlier service benchmarks](../performance/)

![At recorded speed the verifier waits two keyframes before checking a loop. At higher replay rates later frames can accumulate while earlier requests are running.](../../../media/decision-age.png)

## What changed when I compressed the schedule?

The three recorded runs used the same 331 keyframes, 3,300,252 LiDAR returns and saved FAST-LIO2 trajectory. Only the client release times changed. Each run recovered the same 205 pairs in the same order, rejected every proposal and matched the [original decision log](../sbs_01.csv) byte for byte.

| Run | Service P95 (ms) | Start delay P95 (ms) | Decision age P95 (s) | Overruns / 330 | Peak pending frames |
|---|---:|---:|---:|---:|---:|
| [Recorded 1×](x1.csv) | 239.37 | 0.26 | 3.22 | 0 | 0 |
| [Recorded 4×](x4.csv) | 233.40 | 0.24 | 0.96 | 4 | 1 |
| [Recorded 8×](x8.csv) | 251.82 | 14486.30 | 14.23 | 264 | 85 |
| [Vertical drift 1×](z.csv) | 283.00 | 0.25 | 3.26 | 0 | 0 |

At 1×, all 330 responses with a following frame arrived by its scheduled release. At 4×, four replies were late, but the backlog never exceeded one frame. At 8×, 85 later frames were already due at the worst point. The last response arrived 14.20 s after the scheduled end of the recording. Measuring the service alone hides the time spent waiting to start.

**Positive control.** I added a linear upward drift reaching 50 cm to the odometry supplied to the scan node. Motion compensation still used the original trajectory. The scan node processed the recorded clouds, including nine sweeps without full motion coverage. The graph node consumed the resulting proposals. All 12 vertical insertions agreed with the [older graph experiment](../replay.csv), including the first at keyframe 170 for query 168. The aligned 3D position RMSE was 10.18 cm over 267 Leica-covered frames. P95 decision age for those 12 insertions was 2.74 s. This checks the acceptance path under a known perturbation. The unmodified recording supplies only rejections.

## What the clocks measure

For an eligible query at index **j**, the scan node runs its [neighbour checks](../../../ros2/clearance_slam/scripts/scan_node.py) when **k = j + 2** arrives. In the table, decision age covers both accepted and rejected proposals. It says how old the evidence is when the client receives an answer. The pose in that reply is stamped for frame k.

1. The [replay clock](../../../slam/ros_pacing.py) schedules each frame at the original elapsed sensor time divided by the rate, rounded to nanoseconds. It keeps the original timestamps inside the ROS messages. A late response never shifts the following release times.
2. The client reads from memory and processes one request at a time. Each row stores four offsets from the same monotonic origin. The release schedule is computed. The start, send and reply times are measured.
3. For each proposal, **age = end[k] − due[j]**. It includes the two-frame window, late start, motion compensation and request preparation, then the local round trip through the scan and graph services. The service timer stops when the client spin returns.
4. An overrun means **end[k] > due[k+1]**. Equality is on time and the last frame has no next release. Peak pending counts how many later frames were already due strictly before any single reply. It measures schedule backlog in the replay client. There is no asynchronous DDS queue measurement here.

| Interval | Calculation | Population |
|---|---|---:|
| Start delay | begin[k] − due[k] | 331 frames |
| Preparation | send[k] − begin[k] | 331 frames |
| Service | end[k] − send[k] | 331 frames |
| Response from scheduled release | end[k] − due[k] | 331 frames |
| Observation window | due[k] − due[j] | 205 proposals |
| Decision age | end[k] − due[j] | 205 proposals |

Percentiles are computed from individual intervals. Adding separate P95 values would combine different frames. At 4× and 8×, all intervals are wall time on the compressed schedule.

## Scope

I measured one pass per condition on an i7-13700H laptop running Ubuntu 24.04 and ROS 2 Jazzy. Each pass started fresh nodes with four registration workers, the batch backend and single-threaded OpenBLAS and OpenMP. Recorded runs used logical CPUs 0, 2, 4, 6 and 8 in order of increasing rate. The drift control overlapped part of the first two runs in a separate ROS domain on CPUs 10, 12–15. CPU affinity leaves shared memory and thermal effects. Treat timings as local observations.

File reads, live LiDAR acquisition, upstream odometry and flight control fall outside the clock. The client preserves every frame and waits for the previous response. A live source with finite buffers could drop frames. These data establish neither a sustainable maximum rate nor onboard timing guarantees.

## Reproduce

From the repository root with NumPy and SciPy, audit all four saved traces and rebuild the summary. The tests check the reference decisions, order, exact-deadline case, skipped frames, clock corruption and percentile calculations. Install Matplotlib for the final command.

~~~bash
python3 -m slam.ros_latency results_local/latency-audit
cmp results_local/latency-audit/summary.csv results/ros2/latency/summary.csv
python3 -m unittest slam.test_ros_latency -v
python3 -m slam.plot_ros_latency
~~~

For a fresh measurement, [build the Jazzy overlay](../../../ros2/) and [extract the timed SBS 01 returns](../#reproduce-the-scan-test). The [runner](../../../ros2/pace.sh) executes all four cases sequentially and inherits CPU affinity. Choose a new output directory. The audit checks results independently of machine speed.

~~~bash
source /opt/ros/jazzy/setup.bash
source results_local/ros2/install/setup.bash
bash ros2/pace.sh results_local/sweeps/sbs_01.npz results_local/paced
~~~

[NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/) by Thien-Minh Nguyen and colleagues supplied the flight data. Selected scans, perturbed poses, timing traces and the derived figure retain [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). See the [software license](../../../LICENSE) for code.
