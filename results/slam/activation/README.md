# Loop activation replay

[Findings](../../../docs/loop-activation.md) · [Frozen test](../../../docs/activation-protocol.md) · [Gate](../../../slam/activation.py) · [Regression tests](../../../slam/test_activation.py)

## Reproduce

Use Bash at the repository root. I used Ubuntu 24.04, ROS 2 Jazzy, GTSAM 4.2 and Python 3.12 with the [native build dependencies](../../../docs/robust-replay.md#check-the-archive-without-raw-recordings). The replay reads committed [deskewed measurements](../deskew/), [keyframe tracks and KITTI search results](../cross/) and the KITTI 06 yaw calibration. No ROS bags are required.

~~~bash
source /opt/ros/jazzy/setup.bash
cmake -S slam/gtsam -B results_local/build -DCMAKE_BUILD_TYPE=Release
cmake --build results_local/build
ctest --test-dir results_local/build --output-on-failure
unset PYTHONPATH
python3 -m venv results_local/activation-env
source results_local/activation-env/bin/activate
python -m pip install numpy==1.26.4 scipy==1.11.4
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m unittest slam.test_activation -v
WORKERS=4 bash slam/replay_activation.sh results_local/activation
~~~

Use a new output folder. The first pass scores final graphs and partial recordings. The second performs 638 prefix solves for immutable output replay. Jobs run independently and outputs are reassembled in timestamp order. Numerical differences between builds are possible. For the figure install matplotlib 3.11.2 and run `python -m slam.plot_activation` from the root.

## Inputs and units

Search uses the corrected front end's 188 and 84 surviving pairs. Fixed uses the 190 and 77 earlier pairs refitted with the same returns and initializations. The decision starts at the release of each archived proposal. In the fixed experiment this is the availability time of the original verification. The earlier scan processing itself is offline.

For elapsed fraction u of the stored trajectory, unit adds u times (0.50, 0.25, 0.05, 0.02) in metres and radians to the odometry chain. Half, double and reverse multiply the vector by 0.5, 2 and −1. Lateral rotates its horizontal part by 90°. Late replaces u with max(0, 2u−1). The injection generator uses the full duration. The gate receives only endpoint poses, a relative transform and event times. Prefixes are slices of the same perturbed chain.

## Files

* `events.csv` logs 3,845 proposal decisions across 29 cases. Indices are zero-based. Times in seconds are relative to the first keyframe. Translation corrections are in the odometry frame. Support fields contain query indices. A supporter need not have been inserted.
* `scores.csv` contains 292 rows. There are four policies for 29 complete cases, 48 additional prefix rows and 128 equal-count controls. Prefix length rounds up. Never and empty selections return the chain directly. The switch sum is the sum of squared fitted switch values. Random subsets are retrospective, with no first decision time. Each subset uses a fresh NumPy default_rng with its row's seed.
* `comparison.csv` gives final RMSE in metres, first insertion time and count. Excess is consensus RMSE minus the better constant baseline. Negative means a lower error than both. Recovery is (never − consensus) / (never − always) only when always improves on never. Near-zero denominators make this ratio unstable. Use the errors in metres for comparisons. The random control reports the median and the count of strict improvements over consensus.
* `decision.json` applies the predefined criteria to the two search graphs, recorded and unit drift only. It does not evaluate the post-hoc emitted poses or deployment readiness.
* `emitted.csv` and `trace.csv` give 16 aggregate results and 3,784 keyframe outputs. Correction magnitudes are computed before alignment. Errors are measured after a single rigid fit of each emitted trajectory to its available Leica positions. Empty errors mean missing reference coverage. No earlier poses are changed after emission.

## Source and reuse

Thien-Minh Nguyen and colleagues, [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/), [source recordings](https://huggingface.co/datasets/Yuan-Shenghai/NTU-VIRAL-DATASET). Flight-derived records and the [figure](../../../media/loop-activation.png) retain [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). Andreas Geiger, Philip Lenz and Raquel Urtasun, [KITTI Vision Benchmark Suite](https://www.cvlibs.net/datasets/kitti/), CVPR 2012. KITTI-derived records retain [CC BY-NC-SA 3.0](https://creativecommons.org/licenses/by-nc-sa/3.0/). Transformations include sampling, registration, synthetic perturbation, decision filtering, optimization and scoring. The software license applies separately.
