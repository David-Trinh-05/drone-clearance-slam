# Reproduce adaptive height verification

[Report](../../../docs/adaptive.md) · [Frozen protocol](../../../docs/adaptive-protocol.md) · [Estimator](../../../slam/adaptive.py) · [Tests](../../../slam/test_adaptive.py)

## Graph replay from the archive

Run from the repository root in Bash on Ubuntu 24.04. Use ROS 2 Jazzy, GTSAM 4.2 and the [native build dependencies](../../../docs/robust-replay.md#check-the-archive-without-raw-recordings). The first workflow runs all 360 comparisons from saved poses, registrations, curvature and votes. It does not need sensor bags. Use a fresh output folder for each replay.

~~~bash
source /opt/ros/jazzy/setup.bash
cmake -S slam/gtsam -B results_local/build -DCMAKE_BUILD_TYPE=Release
cmake --build results_local/build
ctest --test-dir results_local/build --output-on-failure
unset PYTHONPATH
python3 -m venv results_local/adaptive-env
source results_local/adaptive-env/bin/activate
python -m pip install numpy==1.26.4 scipy==1.11.4
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m unittest slam.test_adaptive -v
OUT=results_local/adaptive
python -m slam.adaptive_study "$OUT" --workers 4
python -m slam.adaptive_audit "$OUT"
python -m slam.adaptive_diagnostics "$OUT"
for f in scores.csv events.csv trace.csv audit.csv decision.json ceiling.csv calibration.csv; do
    cmp "$OUT/$f" "results/slam/adaptive/$f"
done
~~~

The byte comparison targets the same numerical environment. Solver and library differences can change the last digits across machines. For a different build verify admission IDs, counts, timing and the decision, then compare errors at numerical tolerance. The unit tests repeat recorded and upward runs on all five flights. To regenerate the report image install matplotlib 3.11.2 and run **python -m slam.plot_adaptive**.

## Rebuild votes and the new front end

Follow the [four earlier recordings](../height/README.md#recompute-all-votes-from-time-tagged-returns) through sweep extraction. The four old flights use committed measurements. A mismatch against any original vote fails the rebuild. For the new flight use [sbs_01.zip at the pinned revision](https://huggingface.co/datasets/Yuan-Shenghai/NTU-VIRAL-DATASET/blob/4a1b869551e7baff1eb6157a61c2f5c3e3d5ffbd/sequences/sbs_01.zip). Extract it under DATA and check these SHA-256 digests.

| File | SHA-256 |
|---|---|
| sbs_01.zip | 16063577be7b0d8b6ca89e40cf3ec45d603469048e7d989d25bab88f3950c390 |
| sbs_01/sbs_01.bag | c526052a3f43e7907264ace4590303db1d21a013d157b4b47cee00c1f9332bc9 |

~~~bash
python -m pip install rosbags==0.11.11
FRONT=results_local/adaptive-front
SWEEPS=results_local/sweeps
BAG="$DATA/sbs_01/sbs_01.bag"
python -m slam.bounded_front "$BAG" "$FRONT" --name sbs_01 --sweeps "$SWEEPS"
for n in eee_02 eee_03 nya_01 sbs_02 sbs_01; do
    python -m slam.adaptive_front "$n" "$SWEEPS" "$FRONT"
done
OUT=results_local/adaptive-new
python -m slam.adaptive_study "$OUT" --front "$FRONT"
python -m slam.adaptive_audit "$OUT"
python -m slam.adaptive_diagnostics "$OUT" --front "$FRONT"
~~~

The published [SBS estimate](../../odometry/sbs_01.csv) fixes the odometry stream. To run FAST-LIO2 again follow the [ROS setup](../../../REPRODUCE.md#build-and-replay-ntu-viral) in a separate working copy. In a new shell set BAG to the extracted file and choose an unused domain. The command below replaces the SBS estimate in that copy. Rerun the front end in a new directory. ROS scheduling can change the number of keyframes and the score.

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/fast-lio-jazzy/install/setup.bash
export ROS_DOMAIN_ID=179 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
results_local/adaptive-env/bin/rosbags-convert --src "$BAG" --dst results_local/sensors \
  --dst-storage mcap --dst-typestore ros2_jazzy --include-topic /os1_cloud_node1/points /imu/imu
REPLAY_RATE=1 bash odometry/replay.sh results_local/sensors results_local/flight
unset PYTHONPATH
results_local/adaptive-env/bin/python odometry/evaluate.py "$BAG" results_local/flight/odom \
  --save-estimate results/odometry/sbs_01.csv > results_local/sbs_01.json
~~~

## Reading the results

| Files | Contents |
|---|---|
| **sbs_01.npz**, **sbs_01.csv**, **sbs_01-frames.csv**, **geometry/** | Poses and reference mask, retrieval and delayed verification, deskew and directional curvature |
| **\*-votes.csv** | One row per available pair per profile. Heights, median absolute deviations and jackknife scales are in metres. Sector counts range from zero to eight. |
| [scores](scores.csv) | One row per trial. Times start at the first keyframe. Blank first_z_s means no additional vertical insertion. |
| [events](events.csv) | Peer IDs, current check, uncertainty scale, gate limit, blend share and retained fraction of vertical information. Peer −1 means absent. Only extra=1 receives a new measurement. |
| [trace](trace.csv) | Emitted errors and adjustment sizes on the original, mixed and both vertical ramps for pair, verified and adaptive. Error is blank without reference coverage. |
| [audit](audit.csv) and [decision](decision.json) | Counts, first response, mean blend share, mean information retention and per-flight criteria |
| [ceiling](ceiling.csv) | Secondary fixed 13 cm comparison. Eligible counts include only reliable, vertical-only proposals. Identical selections reuse the same solve. |
| [calibration](calibration.csv) | Original recording only. Absolute difference between each reliable vote and a post-hoc prism-derived body-height proxy, grouped by predicted spread. |

**Sources and reuse.** Thien-Minh Nguyen and colleagues, [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/), IJRR 2022. [Source recordings](https://huggingface.co/datasets/Yuan-Shenghai/NTU-VIRAL-DATASET/tree/4a1b869551e7baff1eb6157a61c2f5c3e3d5ffbd/sequences). Derived estimates, geometry, votes, traces, tables and [figure](../../../media/adaptive.png) retain [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). Changes include odometry estimation, deskew, filtering, perturbation, graph optimization, analysis and plotting. Software is licensed separately.
