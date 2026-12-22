# Replaying the loop density comparison

[Findings](../../../docs/loop-density.md) · [Protocol](../../../docs/loop-density-protocol.md) · [Replay code](../../../slam/density_study.py) · [Tests](../../../slam/test_density.py)

Run from the repository root in Bash. The archive uses the [deskewed registrations](../deskew/), [keyframe tracks](../cross/), KITTI 06 yaw model and recorded Leica positions. No ROS bags or new registration runs are required. The reference build used Ubuntu 24.04, ROS 2 Jazzy, GTSAM 4.2 and Python 3.12. Install the [native build prerequisites](../../../docs/robust-replay.md#check-the-archive-without-raw-recordings) first.

~~~bash
source /opt/ros/jazzy/setup.bash
cmake -S slam/gtsam -B results_local/build -DCMAKE_BUILD_TYPE=Release
cmake --build results_local/build
ctest --test-dir results_local/build --output-on-failure
unset PYTHONPATH
python3 -m venv results_local/density-env
source results_local/density-env/bin/activate
python -m pip install numpy==1.26.4 scipy==1.11.4
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m unittest slam.test_density -v
python -m slam.density_study results_local/density --workers 4
~~~

Choose a separate output folder for each replay. Compare the CSVs and decision with this directory. Floating-point switch values can vary slightly between builds. To regenerate the figure from the committed CSV, install matplotlib 3.11.2 and run `python -m slam.plot_density`.

## Reading a row

Each flight has two sets of measurements. Fixed uses mode `both` with original pairs and seeds. Search uses the final accepted constraints after full retrieval on corrected scans. Drift 1 adds a time-linear chain offset ending at (0.50, 0.25, 0.05) m and 0.02 rad. Each of the eight combinations contains 75 conditions, giving 592 native graph solves plus eight odometry baselines.

* `scores.csv` gives the position RMSE and 95th percentile error in metres after one rigid alignment of the predicted prism at the valid keyframes. Window 0 marks the two baselines. Other policies use 2, 5 or 10 s. The five-second controls include 32 random subsets with the same size as thinning and 32 shuffled assignments of the density weights.
* In the NPZ named by flight, source and drift, `ids` holds earlier and later keyframe indices. The zero-based CSV row field selects the corresponding row of `weights` and `switches`. Columns follow the order in ids. Excluded loops have zero weight and a zero placeholder for the switch. The nominal sum is the sum of weights. The switched sum is the sum of weight times squared fitted switch, a diagnostic of the fitted residual coefficients.
* `comparison.csv` summarizes the five-second comparisons in metres. The two better-count columns count strict improvements of random subsets over greedy thinning and shuffled assignments over local density. Minima and maxima describe the sampled policies only.
* `correlation.csv` uses signed prism distance errors of fixed pairs with two known endpoints. Links count unordered neighbouring pairs. The permutation range uses the 2.5th and 97.5th percentiles. `decision.json` records the predefined rule on the two original, unperturbed fixed graphs.

## Source

Thien-Minh Nguyen and colleagues, [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/) and [data archive](https://huggingface.co/datasets/Yuan-Shenghai/NTU-VIRAL-DATASET). Derived measurements, weights, scores and the [figure](../../../media/loop-density.png) retain [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). Changes include registration, temporal filtering, reweighting, graph optimization and visualization. Software licensing is separate.
