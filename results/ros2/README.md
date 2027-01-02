# From LiDAR returns to graph decisions

[Early loop decisions](early/) · [Paced replay and decision age](latency/) · [Timing and iSAM2](performance/) · [Build the ROS 2 package](../../ros2/) · [Graph replay](replay.csv) · [Scan replay](sbs_01.csv) · [Reference experiment](../../docs/adaptive.md)

## Did the port change any loop decisions?

I replayed the five NTU VIRAL flights under nine conditions each, including the unmodified recordings. The [client](../../slam/ros_replay.py) passes sensor-derived inputs to the installed C++ graph service. It checks the two support indices, admission route, insertion count, timestamp and the map-to-odom transform against each response. The decision log and Leica reference never enter the service.

| Flight | Keyframe requests | Proposals | Insertions | Vertical subset |
|---|---:|---:|---:|---:|
| eee_02 | 2,718 | 1,692 | 355 | 74 |
| eee_03 | 1,539 | 756 | 141 | 19 |
| nya_01 | 2,952 | 1,908 | 224 | 39 |
| sbs_02 | 2,961 | 1,962 | 367 | 66 |
| sbs_01 | 2,979 | 1,845 | 211 | 24 |
| **Total** | **13,149** | **8,163** | **1,298** | **222** |

Every proposal matched its [archived decision](../slam/adaptive/events.csv). The 45 RMSE and 95th percentile values matched the saved reference to nine decimal places in metres on the test machine. The replay allows 1e−6 absolute error in metres or degrees across builds. It also verifies the correction limits. Each row reuses one flight under multiple perturbations. This checks implementation parity and preserves the [known lateral regression](../../docs/adaptive.md).

Run **bash ros2/verify.sh** after following the [build instructions](../../ros2/). The output is results_local/ros2-replay.csv. For a shorter check with the overlay sourced, run the following.

~~~bash
python3 -m slam.ros_replay results_local/short.csv --names nya_01 sbs_01 --cases recorded vertical
~~~

## Can the nodes recover the candidates from actual scans?

A separate [two-node replay](../../slam/ros_sweeps.py) sends body-frame PointCloud2 and estimated Odometry through the scan service on the original sbs_01. The input contains 3,300,252 returns from 331 keyframes. The deskew stage had continuous motion coverage for 322 sweeps. The other nine used uncompensated points, following the earlier experiment. The Python node recovered all **205 candidate pairs in order**. The C++ graph admitted **zero** on this unmodified recording, matching the baseline. RMSE was 8.90 cm over 267 keyframes with Leica coverage after rigid alignment.

The unmodified flight checks candidate reconstruction and rejection. In a [paced replay with a 50 cm upward odometry ramp](latency/), the two nodes also reproduced the 12 expected vertical insertions from actual point clouds. The [synthetic room test](../../ros2/clearance_slam/test/transport.py) exercises successful insertion from point clouds with injected horizontal drift. The [demo](../../ros2/clearance_slam/scripts/demo.py) exercises a vertical insertion directly. The full scan test uses the saved FAST-LIO2 trajectory. Timing guarantees, robustness to arbitrary sensor faults and operation on flight hardware remain open.

### Reproduce the scan test

Use the [pinned SBS 01 recording and checksums](../slam/adaptive/README.md#rebuild-votes-and-the-new-front-end). Set BAG to the extracted bag path. In a Python environment with NumPy, SciPy and rosbags 0.11.11, extract the selected returns once from the repository root.

~~~bash
python - "$BAG" <<'PY'
from pathlib import Path
import sys
from slam.deskew_data import capture
capture("sbs_01", Path(sys.argv[1]), Path("results_local/sweeps"), tracks=Path("results/slam/adaptive"))
PY
~~~

In the ROS 2 Jazzy shell with the installed overlay, run the replay from the repository root. It launches both nodes in a dedicated namespace. Allow several minutes. Columns anchor and query are blank when no verified candidate was sent. The deskewed flag records motion coverage. Decision codes are defined in [PushKeyframe](../../ros2/clearance_slam/srv/PushKeyframe.srv).

~~~bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 -m slam.ros_sweeps results_local/sweeps/sbs_01.npz results_local/scans.csv
cmp results_local/scans.csv results/ros2/sbs_01.csv
~~~

Data derived from [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/) by Thien-Minh Nguyen and colleagues. The [source recordings](https://huggingface.co/datasets/Yuan-Shenghai/NTU-VIRAL-DATASET/tree/4a1b869551e7baff1eb6157a61c2f5c3e3d5ffbd/sequences) were filtered, motion compensated where covered, registered and scored. Data products retain [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). See the separate [software license](../../LICENSE).
