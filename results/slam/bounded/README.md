# Earlier loop activation with bounded corrections

[Findings](../../../docs/bounded.md) · [Frozen plan](../../../docs/bounded-protocol.md) · [Gate and output](../../../slam/bounded.py) · [Tests](../../../slam/test_bounded.py)

## Replay the graphs without sensor bags

Run from the repository root in Bash. I used Ubuntu 24.04, ROS 2 Jazzy, GTSAM 4.2, Python 3.12 and the [native build dependencies](../../../docs/robust-replay.md#check-the-archive-without-raw-recordings). Each output directory must be new.

~~~bash
source /opt/ros/jazzy/setup.bash
cmake -S slam/gtsam -B results_local/build -DCMAKE_BUILD_TYPE=Release
cmake --build results_local/build
ctest --test-dir results_local/build --output-on-failure
unset PYTHONPATH
python3 -m venv results_local/bounded-env
source results_local/bounded-env/bin/activate
python -m pip install numpy==1.26.4 scipy==1.11.4
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m unittest slam.test_bounded -v
python -m slam.bounded_dev results_local/development.csv
python -m slam.bounded_study results_local/bounded --workers 4
~~~

Compare scores, trace, decision and development table with this directory. Different solver builds can introduce small numerical differences. Install matplotlib 3.11.2 and run **python -m slam.plot_bounded** to rebuild the figure from the committed scores.

## Rebuild the held-out front end

The replay above uses stored odometry and registrations. To rerun the sensor pipeline download [nya_01.zip](https://huggingface.co/datasets/Yuan-Shenghai/NTU-VIRAL-DATASET/blob/4a1b869551e7baff1eb6157a61c2f5c3e3d5ffbd/sequences/nya_01.zip) at that revision. The download wraps another zip of the same name. Extract each in its own directory. Check both hashes.

| File | SHA-256 |
|---|---|
| Outer zip | 3eb0ede8f85148a41799fa10a29325975e3abf5ea58ec8d0f93df26baaa73646 |
| nya_01.bag | 8e8655cea434bf78cb037a05bde4726e72a434cd37197e309a97d0c376e10061 |

Use a separate working copy to avoid overwriting the published estimate. Follow the [FAST-LIO2 setup](../../../REPRODUCE.md#build-and-replay-ntu-viral) with the pinned ROS 2 port, a free ROS domain and local discovery. Set BAG to the extracted bag path. Keep the same LiDAR and prism extrinsics. The replay used the original timestamps and 1× playback of 3,950 Ouster and 153,239 IMU messages. The exact number of resulting poses depends on scheduling.

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/fast-lio-jazzy/install/setup.bash
export ROS_DOMAIN_ID=174 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source results_local/bounded-env/bin/activate
python -m pip install rosbags==0.11.11
rosbags-convert --src "$BAG" --dst results_local/sensors --dst-storage mcap \
  --dst-typestore ros2_jazzy --include-topic /os1_cloud_node1/points /imu/imu
REPLAY_RATE=1 bash odometry/replay.sh results_local/sensors results_local/flight
unset PYTHONPATH
python odometry/evaluate.py "$BAG" results_local/flight/odom \
  --save-estimate results/odometry/nya_01.csv > results_local/nya_01.json
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m slam.bounded_front "$BAG" results_local/front --workers 4
python -m slam.bounded_study results_local/fresh --front results_local/front --workers 4
~~~

Alternatively skip ROS playback and run the last two commands against the [archived FAST-LIO2 CSV](../../odometry/nya_01.csv). The [full-rate odometry report](../../odometry/nya_01.json) interpolates at Leica timestamps. The graph study uses valid keyframe timestamps. Those sample sets differ. See the [deskew replay](../deskew/) for the EEE front ends.

## Read the evidence

* **nya_01.npz** contains scan-end stamps, FAST-LIO2 pose matrices, reference coverage and prism positions for valid frames. **nya_01-frames.csv** logs sweep coverage. **nya_01.csv** uses the [cross-dataset retrieval format](../cross/) with the resampled clouds. Each verified proposal needs two subsequent keyframes for release.
* **development.csv** contains the candidate grid on EEE only. Horizontal 1 uses an xy minimum. Horizontal 0 uses xyz. Age measures query time minus anchor time in seconds.
* **scores.csv** has seven policies for each of eight profiles on three flights. Never means odometry alone. Always takes every verified loop. Consensus uses the old triple. Pair uses the new gate. Immediate applies each graph revision at release. Bounded follows the same revisions in limited steps. Empty first times indicate zero insertions. Step norms measure only the correction from the propagated pose. Total step sums their magnitudes.
* **trace.csv** stores the immutable xyz and yaw (radians), elapsed seconds, zero-based frame indices, supporting query, insertion, applied increments and aligned residuals for the two primary profiles. Missing residuals indicate gaps in reference coverage. A correction can continue between insertions.
* **decision.json** uses only the held-out recorded and unit runs. The comparison with always-on is secondary. The [perturbations](../activation/) act on odometry after search, with an additional vertical-only profile reaching +0.50 m. The gate has no input for profile, flight identity or reference position.

## Source and reuse

Thien-Minh Nguyen and colleagues, [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/), IJRR 2022. [Source recordings](https://huggingface.co/datasets/Yuan-Shenghai/NTU-VIRAL-DATASET/tree/4a1b869551e7baff1eb6157a61c2f5c3e3d5ffbd/sequences). Flight-derived estimates, tables, traces and [figure](../../../media/bounded.png) retain [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). Changes include odometry, interpolation, motion compensation, registration, synthetic perturbation, graph optimization, bounded output, scoring and plotting. Software is licensed separately.
