# Ouster deskew replay

[Findings](../../../docs/deskew.md) · [Predefined test](../../../docs/deskew-protocol.md) · [Implementation](../../../slam/deskew.py) · [Tests](../../../slam/test_deskew.py)

## Replay archived measurements without ROS bags

Run in Bash from the repository root. I used Ubuntu 24.04, ROS 2 Jazzy, GTSAM 4.2, Python 3.12 and the [native build dependencies](../../../docs/robust-replay.md#check-the-archive-without-raw-recordings). Pick a fresh output directory each time.

~~~bash
source /opt/ros/jazzy/setup.bash
cmake -S slam/gtsam -B results_local/build -DCMAKE_BUILD_TYPE=Release
cmake --build results_local/build
ctest --test-dir results_local/build --output-on-failure
unset PYTHONPATH
python3 -m venv results_local/deskew-env
source results_local/deskew-env/bin/activate
python -m pip install numpy==1.26.4 scipy==1.11.4
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python -m unittest slam.test_deskew -v
bash slam/replay_deskew.sh results_local/deskew-graph
~~~

The tests include real timed returns for one pair per flight, synthetic motion, gaps, ICP and every graph condition. The graph command recomputes trajectories, per-pair errors, speed summaries, stages and the decision using archived registrations. For the figure install matplotlib 3.11.2 and run `python -m slam.plot_deskew`.

## Rebuild from timed returns

Use the two [NTU VIRAL bags and checksums](../cross/README.md#rebuild-the-front-end) under DATA. The same committed [FAST-LIO2 estimates](../../odometry/) and [prior transfer tracks and decisions](../cross/) are required. Reference positions enter only the scoring step. To replay from a prepared sweep cache skip extraction and pass its directory as the second argument of the script.

~~~bash
python -m pip install rosbags==0.11.11
for name in eee_02 eee_03; do
    python -m slam.deskew_data "$name" "$DATA/$name/$name.bag" results_local/sweeps
done
WORKERS=4 bash slam/replay_deskew.sh results_local/deskew-full results_local/sweeps
~~~

Extraction keeps returns in [2,80) m before applying the extrinsic and preserves their original order. The scan end is based on the maximum time offset before filtering. A mismatched keyframe clock or a mismatch with the archived raw ICP transforms stops the replay. Full registration uses SciPy and numerical results can vary slightly by build.

## Reading the files

* `*-frames.csv` records original scan indices, filtered return counts and motion coverage. The speed and angular rate are endpoint changes divided by sweep duration. The last column is the 95th percentile of point corrections before voxel selection. A missing speed means the whole scan stayed raw.
* `*-example.npz` contains timed sensor points in metres, nanosecond offsets and durations, keyframe indices and body lever arm. The example maximizes the smaller of the two endpoint speeds among covered original pairs. No reference errors were used to choose it.
* `*-pairs.csv` gives fixed-pair registrations for raw, translation, rotation, both and resampled points. Each row contains a fit flag, overlap, projected xyz in metres and yaw in radians. `*-search.csv` follows the [previous query format](../cross/README.md#archive-layout) after full retrieval and verification on compensated, resampled scans.
* `*-errors.csv` compares predicted and measured prism distances. Empty fields denote missing Leica coverage. `displacement.csv` summarizes absolute scalar errors. `stages.csv` compares retrieval and filtering at 8 m.
* `trajectories.csv` holds 24 solved trajectories and four odometry baselines across both flights. Shared, added and removed refer to the original accepted pair IDs. Drift 1 uses the same time-linear endpoint perturbation of (0.50, 0.25, 0.05) m and 0.02 rad as the transfer test. `decision.json` compares unperturbed fixed-pair RMSE to raw loops and to odometry separately.

## Source and reuse

Thien-Minh Nguyen and colleagues, [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/), [flight archive](https://huggingface.co/datasets/Yuan-Shenghai/NTU-VIRAL-DATASET/tree/4a1b869551e7baff1eb6157a61c2f5c3e3d5ffbd/sequences). The derived returns, records and [figure](../../../media/deskew.png) retain [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). Changes include filtering, time interpolation, coordinate transformation, registration, scoring and visualization. The software license applies separately.
