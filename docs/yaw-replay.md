# Replay the held-out yaw calibration study

[Study](yaw-calibration.md) · [Frozen protocol](calibration-protocol.md) · [Archived measurements](../results/slam/calibration/)

## Offline regression checks

Start in the repository root. I used Ubuntu 24.04, ROS 2 Jazzy, GTSAM 4.2, GCC 13.3 and Python 3.12. The following checks require no KITTI downloads. The test suite verifies the model boundary, turn classification, reference projection, shrinkage, segment selection, paired cases, outcome rule, selected native solves and the single-loop cost audit.

```bash
sudo apt-get install curl unzip cmake make g++ ros-jazzy-gtsam libboost-all-dev libeigen3-dev libtbb-dev python3-venv
source /opt/ros/jazzy/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
cmake -S slam/gtsam -B results_local/build -DCMAKE_BUILD_TYPE=Release
cmake --build results_local/build
ctest --test-dir results_local/build --output-on-failure
unset PYTHONPATH
python3 -m venv results_local/yaw-env
source results_local/yaw-env/bin/activate
python -m pip install numpy==1.26.4 scipy==1.11.4
python -m unittest slam.test_yaw_calibration slam.test_robust slam.test_native_graph -v
```

To redraw the KITTI 07 figure from the archived tables, run the following commands.

```bash
python -m pip install matplotlib==3.11.2 contourpy==1.3.2
python -m slam.plot_yaw
```

## Refit and re-score without LiDAR downloads

Use the public training portion of [KITTI odometry](https://www.cvlibs.net/datasets/kitti/eval_odometry.php). Obtain the calibration and pose ZIPs under the [dataset terms](https://www.cvlibs.net/datasets/kitti/). The following Bash commands fetch just those two small archives, check the digests and extract files for 05, 06 and 07. Run in the environment above.

```bash
DATA=$(mktemp -d)
base=https://s3.eu-central-1.amazonaws.com/avg-kitti
curl -fL "$base/data_odometry_calib.zip" -o "$DATA/calib.zip"
curl -fL "$base/data_odometry_poses.zip" -o "$DATA/poses.zip"
(
  cd "$DATA" || exit 1
  sha256sum -c <<'SUMS' || exit 1
fa45d2bbff828776e6df689b161415fb7cd719345454b6d3567c2ff81fa4d075  calib.zip
a969190799bb3fc4a15f5f0675b1ee6b7067292599b3269bdafc1e5ba883b9e1  poses.zip
SUMS
  unzip -q calib.zip 'dataset/sequences/0[567]/*.txt'
  unzip -q poses.zip 'dataset/poses/0[567].txt'
)
bash slam/replay_calibration.sh "$DATA" results_local/yaw-replay
```

Choose a new output directory for each run. The [script](../slam/replay_calibration.sh) recomputes the scales from 06, verifies them against the archived model and applies the frozen parameters to both test graphs. It rebuilds the scores and checks them against the published rows. The only files read for fitting are the [06 graph](../results/slam/robust/kitti06.json) and KITTI 06 calibration, times and poses. The test references are used for evaluating yaw and trajectories. The weight assignment uses odometry alone.

The last check compares CSV and decision files byte for byte. Minor platform-dependent floating point changes can cause this strict comparison to fail. Inspect the individual differences before drawing conclusions. The fitted parameter comparison uses a relative tolerance of 1e−9 and an absolute tolerance of 1e−12.

## Optional scan reconstruction

The frozen graph route above avoids downloading the large [Velodyne archive](https://s3.eu-central-1.amazonaws.com/avg-kitti/data_odometry_velodyne.zip). For a new front-end run, extract the 05 and 07 scans to `$DATA/dataset/sequences/05/velodyne/` and `$DATA/dataset/sequences/07/velodyne/`. Keep the six-digit filenames. I retrieved only those ZIP entries with range reads and checked each ZIP member's CRC. The digests below cover concatenated scan files in ascending filename order.

```text
442a9f5327d7fb7f07cbaa0a24903091404affab62387e9c55058a4848a1b688  05 (2,761 scans)
d245f66f56700ce93697b58c3b0ddeefa56460e93ade091820aef6baeb7296e5  07 (1,101 scans)
```

```bash
python -m pip install numpy==1.26.4 scipy==1.11.4 kiss-icp==1.3.0
OUT=results_local/yaw-new
mkdir -p "$OUT"
for id in 05 07; do
  cat "$DATA/dataset/sequences/$id/velodyne/"*.bin | sha256sum
  python -m slam.transfer_data "$DATA" "kitti$id" "$OUT/$id.npz"
  python -m slam.transfer_loops "kitti$id" "$OUT/$id.npz" "$DATA/kitti$id.json"
  python -m slam.yaw_study "$DATA" "kitti$id" "$OUT"
done
python -m slam.yaw_report "$OUT"
python -m slam.yaw_distance "$DATA" "$OUT/distance.csv"
```

Rebuilding the odometry can change the candidate ordering and accepted measurements. Check the list of endpoints, overlap and count first. This path uses four KISS-ICP registration threads for 05 and 07. The original 06 graph used a single registration thread. The [previous scan protocol](robust-replay.md#regenerate-the-external-graphs) documents the KITTI correction, keyframe stride and matching process. The [07 cost audit](../slam/yaw_failure.py) specifically requires the archived loop 2–107.
