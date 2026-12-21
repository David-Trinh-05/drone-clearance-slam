# Cross-dataset replay

[Findings](../../../docs/cross-dataset.md) · [Frozen protocol](../../../docs/cross-protocol.md) · [Tests](../../../slam/test_cross.py)

## Replay the graph without raw datasets

Use Bash at the repository root with Ubuntu 24.04, ROS 2 Jazzy, GTSAM 4.2, Python 3.12 and the [native build dependencies](../../../docs/robust-replay.md#check-the-archive-without-raw-recordings). Each run needs a new output directory.

~~~bash
source /opt/ros/jazzy/setup.bash
cmake -S slam/gtsam -B results_local/build -DCMAKE_BUILD_TYPE=Release
cmake --build results_local/build
ctest --test-dir results_local/build --output-on-failure
unset PYTHONPATH
python3 -m venv results_local/cross-env
source results_local/cross-env/bin/activate
python -m pip install numpy==1.26.4 scipy==1.11.4
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m unittest slam.test_cross -v
bash slam/replay_cross.sh results_local/cross-graph
~~~

Compare the generated decision, labels, stage counts, trajectories and diagnostic to the files here. The tests check both KITTI runs against the earlier search, reconstruct every stage count and rerun the primary trajectories. Floating-point solver results can vary across builds. To regenerate the figure, install matplotlib 3.11.2 and run `python -m slam.plot_cross` from the repository root.

## Rebuild the front end

Follow the [source layout](../../../docs/robust-replay.md#inputs-and-coordinates) for KITTI 06 and 00 (all frames), Maths medium and the two VIRAL bags. Set DATA to that directory. The original run reused previously generated KISS-ICP keyframes and odometry. It regenerated flight scans and references directly from the bags and used the recorded [FAST-LIO2 CSVs](../../odometry/). KISS-ICP threading can affect fresh estimates. The keyframe cache is external to Git. With the prepared cache, only the last command is needed after the graph environment setup.

~~~bash
python -m pip install rosbags==0.11.11 kiss-icp==1.3.0
CACHE=results_local/cross-cache
mkdir -p "$CACHE"
for route in kitti06 kitti00 math; do
    python -m slam.transfer_data "$DATA" "$route" "$CACHE/$route-raw.npz"
    python -m slam.cross_data "$route" "$CACHE/$route-raw.npz" "$CACHE" --root "$DATA"
done
for route in eee_02 eee_03; do
    python -m slam.cross_data "$route" "$DATA/$route/$route.bag" "$CACHE"
done
WORKERS=4 bash slam/replay_cross.sh results_local/cross-full "$CACHE"
~~~

Flight ROS1 bag SHA-256 values in route order

~~~text
eee_02  2b7e4b06b7933b94ee64715fd71364bdc1626c2ef2e7006a8708cf81f4eb51ce
eee_03  1539fdbe89487ffdff543afad9e58971c4334c679d474cbdfc3bd378d31507c8
~~~

## Archive layout

* Each route NPZ contains timestamps, estimated 4×4 transforms, a Boolean reference mask and reference positions in mask order. KITTI and Maths refer to the LiDAR, VIRAL to the prism. For flights the predicted prism is body position plus the rotated lever arm (−0.293656, −0.012288, −0.273095) m. Position interpolation is linear, attitude uses SLERP.
* Route CSVs give query j, matched index i, similarity, yaw seed in degrees, up to five ranked indices per method, cutoff decision and fitted xyz in metres plus yaw in radians. Measurements are archived to nine decimals before graph replay. The reason field describes cutoff, registration or the geometry probe. A verified probe can still fail voting. Delay is the elapsed observation window in seconds, excluding computation.
* In `labels.csv` each method column is the distance in metres to the first ranked candidate. Suffix 5 gives the minimum known distance in the first five. Empty fields lack reference coverage. Each opportunity has a known match somewhere in eligible history. In `stages.csv` the retrieval counts repeat for each policy. Compute recall as hits divided by opportunities and precision as hits divided by hits plus misses. A zero denominator is undefined.
* `trajectories.csv` has 210 conditions, including 192 solves, ten odometry baselines and eight empty-graph fallbacks. Each route and drift setting has five policies with three kernels under motion-dependent noise and one switchable run with original noise. The noise bins use the recorded odometry before injecting drift. `decision.json` applies the original rule on the three transfer recordings only.
* `diagnostic.csv` contains six additional reference-filtered solves. They are for diagnosis only. The main graph has no reference-based edge filter.

## Sources and reuse

Derived records and the flight figure retain the respective dataset terms. Changes include subsampling, coordinate conversion, voxel filtering, pose interpolation, association, registration, optimization and visualization. The software license applies separately.

* Andreas Geiger, Philip Lenz and Raquel Urtasun, [KITTI Vision Benchmark Suite](https://www.cvlibs.net/datasets/kitti/), CVPR 2012. KITTI-derived data use [CC BY-NC-SA 3.0](https://creativecommons.org/licenses/by-nc-sa/3.0/).
* Oxford Robotics Institute, [Newer College multi-camera dataset](https://ori-drs.github.io/newer-college-dataset/multi-cam/), [Maths Institute collection](https://huggingface.co/datasets/ori-drs/newer_college_dataset). Newer College derivatives use [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/).
* Thien-Minh Nguyen and colleagues, [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/), [flight archive](https://huggingface.co/datasets/Yuan-Shenghai/NTU-VIRAL-DATASET/tree/4a1b869551e7baff1eb6157a61c2f5c3e3d5ffbd/sequences). Flight derivatives and [figure](../../../media/cross-dataset.png) use [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/).
