# Reproduce the reserved-return study

[Findings](../../../docs/height.md) · [Frozen protocol](../../../docs/height-protocol.md) · [Estimator](../../../slam/height_check.py) · [Regression tests](../../../slam/test_height.py)

## From archived votes to emitted errors

Run in Bash at the repository root with Ubuntu 24.04, ROS 2 Jazzy, GTSAM 4.2 and the [native dependencies](../../../docs/robust-replay.md#check-the-archive-without-raw-recordings). Use a fresh output directory. This path requires no ROS bags. It reruns the graph and rebuilds three diagnostic registrations from their two sets of point samples.

~~~bash
source /opt/ros/jazzy/setup.bash
cmake -S slam/gtsam -B results_local/build -DCMAKE_BUILD_TYPE=Release
cmake --build results_local/build
ctest --test-dir results_local/build --output-on-failure
unset PYTHONPATH
python3 -m venv results_local/height-env
source results_local/height-env/bin/activate
python -m pip install numpy==1.26.4 scipy==1.11.4
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m unittest slam.test_height -v
OUT=results_local/height
python -m slam.height_study "$OUT" --workers 4
python -m slam.height_diagnosis "$OUT/diagnosis.csv"
python -m slam.height_audit "$OUT"
for f in scores.csv trace.csv events.csv diagnosis.csv decision.json audit.csv; do
    cmp "$OUT/$f" "results/slam/height/$f"
done
~~~

The comparison expects the same numerical environment. Across builds, compare counts and decisions first and inspect numerical differences. For the report figure install matplotlib 3.11.2 and run **python -m slam.plot_height**.

## Recompute all votes from time-tagged returns

Start from the published estimates and the original bags. Follow the [EEE and NYA instructions](../observability/README.md#rebuild-geometry-from-recorded-sweeps) to populate results_local/sweeps for the first three flights. Download [sbs_02.zip at the pinned revision](https://huggingface.co/datasets/Yuan-Shenghai/NTU-VIRAL-DATASET/blob/4a1b869551e7baff1eb6157a61c2f5c3e3d5ffbd/sequences/sbs_02.zip) and extract under DATA.

| File | SHA-256 |
|---|---|
| sbs_02.zip | 8bb4988e8444a2ec102161f00a9f5c9c7d52fce1341172bb6d97b2267746ee22 |
| sbs_02/sbs_02.bag | a568a9e5b97c314202d5f7e5001a49875d2d84c9cfa737064eff95973e116326 |

~~~bash
python -m pip install rosbags==0.11.11
FRONT=results_local/height-front
SWEEPS=results_local/sweeps
BAG="$DATA/sbs_02/sbs_02.bag"
python -m slam.bounded_front "$BAG" "$FRONT" --name sbs_02 --sweeps "$SWEEPS"
for n in eee_02 eee_03 nya_01 sbs_02; do
    python -m slam.height_front "$n" "$SWEEPS" "$FRONT"
done
python -m slam.height_study results_local/height-new --front "$FRONT"
python -m slam.height_diagnosis results_local/height-new/diagnosis.csv --front "$FRONT"
python -m slam.height_audit results_local/height-new
~~~

The old flights reuse archived measurements and curvature. The SBS front end rebuilds both. To generate a fresh SBS estimate use a separate working copy and the [pinned FAST-LIO2 setup](../../../REPRODUCE.md#build-and-replay-ntu-viral). In a new shell set BAG to the extracted file and use an unused local domain. This overwrites only the SBS estimate in that copy. Rerun the front end above with fresh output paths. ROS message scheduling can change the keyframes and scores.

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/fast-lio-jazzy/install/setup.bash
export ROS_DOMAIN_ID=176 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
results_local/height-env/bin/rosbags-convert --src "$BAG" --dst results_local/sensors \
  --dst-storage mcap --dst-typestore ros2_jazzy --include-topic /os1_cloud_node1/points /imu/imu
REPLAY_RATE=1 bash odometry/replay.sh results_local/sensors results_local/flight
unset PYTHONPATH
results_local/height-env/bin/python odometry/evaluate.py "$BAG" results_local/flight/odom \
  --save-estimate results/odometry/sbs_02.csv > results_local/sbs_02.json
~~~

## Reading the files

* **sbs_02.npz** includes estimated body poses, timestamps, valid Leica mask and matched prism positions. **sbs_02.csv** records retrieval, registration and delayed verification. **sbs_02-frames.csv** covers deskew. **geometry/** stores the directional weights' source matrices and eigenvalue diagnostics.
* **\*-votes.csv** contains one vote per releasable pair per profile. A blank height means no mutual pair. XY and heading are recomputed for each profile. **examples.npz** stores resampled and reserved body-frame points for six NYA scans. **diagnosis.csv** reports sensitivity to starting Z, reciprocal correspondences and normal neighborhood size.
* **scores.csv** contains five policies per flight and [profile](../observability/README.md). Distances are in metres, times in seconds and angles in degrees. The first insertion may be a horizontal pair. A blank time means no insertion.
* **events.csv** records verification and insertion separately. Peer columns are supporting query indices, with -1 for no peer. A failed check can still leave a horizontal insertion. **audit.csv** partitions the old extra vertical insertions into four exclusive outcomes. **trace.csv** gives per-frame aligned position errors for the original, mixed and two vertical profiles under pair, full and verified. Missing Leica evidence leaves a blank error.
* **decision.json** evaluates the frozen criteria. A flight with zero additional upward factors cannot demonstrate recovery. The decision requires all four flights.

## Inspect the held-out edges

Run after the graph replay from the repository root. This diagnostic uses the reference only after selecting the additional edges.

~~~bash
python - <<'PY'
from scipy.spatial.transform import Rotation
from slam.bounded_study import load
from slam.cross_data import VALIDATION
from slam.height_diagnosis import proxy
from slam.height_front import ARCHIVE
from slam.robust_report import rows

track, data = load(VALIDATION, ARCHIVE)
body = proxy(track, data["odom"], Rotation.from_quat(data["tilt"]))
for r in rows(ARCHIVE / "events.csv"):
    if r["name"] != VALIDATION or r["case"] != "recorded":
        continue
    if int(r["xy_peer"]) >= 0 or int(r["z_peer"]) < 0:
        continue
    i, j = int(r["i"]), int(r["j"])
    z = [float(r["icp_m"]), float(r["height_m"]), body[j, 2] - body[i, 2]]
    print(i, j, *(round(x * 100, 2) for x in z), r["support"], r["runner"])
PY
~~~

## Data and attribution

Thien-Minh Nguyen and colleagues, [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/), IJRR 2022. [Source sequences](https://huggingface.co/datasets/Yuan-Shenghai/NTU-VIRAL-DATASET/tree/4a1b869551e7baff1eb6157a61c2f5c3e3d5ffbd/sequences). Derived point sets, odometry, graph data, results and [figure](../../../media/height.png) retain [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). Changes include motion compensation, resampling, planar voting, registration, perturbation, optimization, scoring and plotting. The software license applies separately.
