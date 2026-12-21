# Replay temporal loop verification

[Study](temporal-verification.md) · [Protocol](temporal-protocol.md) · [Data dictionary](../results/slam/temporal/README.md)

## Build and test

Run in the repo root with Ubuntu 24.04, ROS 2 Jazzy, GCC 13, GTSAM 4.2 and Python 3.12. The archived regression tests and figure need no KITTI downloads. The solver binary is required for graph replay.

```bash
sudo apt-get install curl unzip cmake make g++ ros-jazzy-gtsam libboost-all-dev libeigen3-dev libtbb-dev python3-venv
source /opt/ros/jazzy/setup.bash
cmake -S slam/gtsam -B results_local/build -DCMAKE_BUILD_TYPE=Release
cmake --build results_local/build
ctest --test-dir results_local/build --output-on-failure
unset PYTHONPATH
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
python3 -m venv results_local/time-env
source results_local/time-env/bin/activate
python -m pip install numpy==1.26.4 scipy==1.11.4
python -m unittest slam.test_temporal_gate -v
python -m pip install matplotlib==3.11.2 contourpy==1.3.2
python -m slam.plot_temporal
```

## Replay the complete graph grid

Obtain the ground truth and calibration ZIPs from [KITTI odometry](https://www.cvlibs.net/datasets/kitti/eval_odometry.php) under the [source terms](https://www.cvlibs.net/datasets/kitti/). In the same shell, the following fetches the small archives and extracts the reference files only.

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
  unzip -q calib.zip 'dataset/sequences/0[057]/*.txt'
  unzip -q poses.zip 'dataset/poses/0[057].txt'
)
bash slam/replay_temporal.sh "$DATA" results_local/temporal-grid
```

The [script](../slam/replay_temporal.sh) rebuilds all per-edge decisions and paired graph solves using the compact scans. It copies the three archived search tables for candidate counts. Each run needs a fresh output directory. Set WORKERS to choose a process count (default 2). Byte comparisons are strict. Different numerical libraries can produce small differences, so inspect any mismatching file.

## Rebuild the searches too

Use the original [KITTI Velodyne data](https://s3.eu-central-1.amazonaws.com/avg-kitti/data_odometry_velodyne.zip). Store the six-digit BIN files under `$DATA/dataset/sequences/00/velodyne/`, and similarly for 05 and 07. The cache builder only reads frames 000000, 000010, 000020 and so on. It applies KITTI scan correction, the original range filter and two voxel sampling passes. Deskew is disabled. Estimated keyframe poses stay frozen so a new multithreaded odometry run cannot change the search. Sampled points are compared exactly with every available compact scan.

```bash
python -m pip install numpy==1.26.4 scipy==1.11.4 kiss-icp==1.3.0
python -m slam.temporal_cache "$DATA" results_local/time-scans
bash slam/replay_temporal.sh "$DATA" results_local/temporal-full results_local/time-scans
```

The full run regenerates candidate lists, initial ICP, reference labels, votes, graph outputs and both result tables. Time the four extra verification policies separately on a quiet machine. Use the one-thread variables above. Graph replay and timing results are stored separately.

```bash
python -m slam.temporal_timing results_local/temporal-timing.csv
```

## Recompute front-end odometry independently

A fresh front-end study needs every raw frame. For 00 I read the ZIP members with CRC verification. The SHA-256 of the concatenated 4,541 BIN files in name order was `690cc46fa961d9b3b3d893e72b4dd9547d330a26aa3f044edbd085a05cf6eaf3`. See [05 and 07 hashes](yaw-replay.md#optional-scan-reconstruction).

```bash
cat "$DATA/dataset/sequences/00/velodyne/"*.bin | sha256sum
python -m slam.transfer_data "$DATA" kitti00 results_local/00-new.npz
python -m slam.transfer_loops kitti00 results_local/00-new.npz results_local/00-new.json
```

Compare the estimated odometry and loop endpoints to [the archived graph](../results/slam/temporal/kitti00.json). These four-thread KISS-ICP results can vary. The archived study rejects caches whose timestamps or odometry are inconsistent with the frozen graph.
