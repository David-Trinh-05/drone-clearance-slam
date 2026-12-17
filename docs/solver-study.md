# When do the same loop constraints help?

**Freezing the accepted matches changes the conclusion.** On two NTU VIRAL flights, closing loops increased trajectory error on the recorded odometry. With the same measurements and increasing synthetic drift, the sign reversed. The first improvement on the sampled grid came at 0.75× drift on `eee_03` and 0.50× on `eee_02`. Neither value is a deployment threshold.

![Signed change in absolute trajectory RMSE for the two flights and four loop uncertainty multipliers](../media/solver-study.png)

[Four-state factor](../slam/gtsam/yaw_factor.hpp) · [C++ solver](../slam/gtsam/main.cpp) · [Experiment](../slam/graph_study.py) · [Tests](../slam/test_native_graph.py)

## 1. What changed?

The [earlier ablation](loop-ablation.md) reran detection on drifted odometry. This time I ran the front end once on each original recording and froze every keyframe, loop pair and loop transform. I used `eee_03` to design the comparison and replayed `eee_02` at 1× as a second sequence with the same settings. Both flights are from one site.

I injected a time-linear perturbation ending at a multiple of (0.50, 0.25, 0.05) m and 0.02 rad of yaw. I recomputed consecutive constraints from the perturbed poses. The seven multipliers were 0, 0.25, 0.50, 0.75, 1, 1.5 and 2. Each condition includes raw odometry, SciPy, twelve 4-DoF GTSAM batch combinations, 4-DoF iSAM2 and two Pose3 runs. These **238 rows** reuse two recordings. They measure sensitivity to the back end, excluding the effects of drift on candidate retrieval or deskewing.

| Flight | Raw poses | Matched Leica samples | Continuous 1 s pairs | Frozen graph | All configurations |
|---|---:|---:|---:|---|---|
| [eee_03](../results/odometry/eee_03.csv) | 1,606 | 2,779 | 2,282 | [97 nodes, 2 loops](../results/slam/solver/eee_03.json) | [119 rows](../results/slam/solver/eee_03.csv) |
| [eee_02](../results/odometry/eee_02.csv) | 2,757 | 5,146 | 4,222 | [92 nodes, 4 loops](../results/slam/solver/eee_02.json) | [119 rows](../results/slam/solver/eee_02.csv) |

The evaluator transforms the calibrated prism offset with each estimated attitude, rejects interpolation gaps over 250 ms and fits a rigid alignment at unit scale separately for each trajectory. The local metric is the RMSE of displacement-vector error over one second. Leica supplies position, so no rotational ground truth is claimed. The [new replay](../results/odometry/eee_02.json) matched 5,146 of 5,512 reference samples. Its largest odometry gap was 688 ms.

## 2. Accuracy

All values are centimetres. The table uses Cauchy loss and the original loop standard deviations.

| Flight and drift | Raw ATE RMSE | 4-DoF batch | 4-DoF iSAM2 | Pose3 batch | 4-DoF batch ATE p95 | Raw → batch 1 s error |
|---|---:|---:|---:|---:|---:|---:|
| eee_03 · 0× | 11.71 | 14.38 | 14.38 | 14.39 | 21.65 | 7.00 → 6.99 |
| eee_03 · 1× | 19.99 | 16.06 | 16.06 | 16.07 | 25.32 | 7.05 → 7.00 |
| eee_02 · 0× | 7.37 | 9.18 | 9.18 | 9.17 | 15.42 | 4.53 → 4.55 |
| eee_02 · 1× | 15.78 | 8.91 | 8.91 | 8.97 | 15.45 | 4.53 → 4.46 |

At 1× injected drift, `eee_03` reached **16.06 cm** with the original pairs 32–73 and 26–78. Redetecting loops in the earlier experiment selected 28–75 and 9–89 and gave **14.33 cm**. The two protocols answer different questions. A final-graph solve also differs from the original sequence of solves at loop insertion.

### Sensitivity and failure analysis

- **Weight mattered more than kernel on the recorded graphs.** Multiplying loop standard deviations by four reduced batch RMSE from 14.38 to 13.80 cm on `eee_03` and 9.18 to 7.54 cm on `eee_02`. Both remained worse than raw. Switching between Gaussian, Huber and Cauchy at the original weight changed RMSE by under 0.01 cm. The multiplier sweep changes loop information relative to fixed odometry information.
- **A low residual does not certify global accuracy.** On `eee_02`, the normalized robust objective fell from 18.37 to 1.15 while aligned RMSE increased. The accepted 5–21 registration had 82% overlap but a scaled information eigenvalue ratio of only 0.00226, just above the 0.002 gate. Pair 5–19 was rejected at 0.00155 despite 79% overlap. The ratio uses the smallest and largest eigenvalues of the weighted ICP normal matrix with the yaw column scaled by 0.5. This suggests weak geometric support. It cannot isolate a causal edge.
- **Proximity is a proxy.** I interpolated Leica prism positions at keyframes and counted candidate revisits separated by 12 s and 6.5 m of odometry travel. At a 1.25 m radius, 2/2 accepted pairs on [eee_03](../results/slam/solver/eee_03-proximity.json) were close, covering 2/18 eligible revisit frames. On [eee_02](../results/slam/solver/eee_02-proximity.json) the counts were 4/4 and 4/31. A 0.75 m radius excludes both accepted pairs on eee_03. One keyframe per flight lacked reference coverage. Cooldown and confirmation suppress repeated matches. These precision and recall proxies cannot label view overlap, relative transform accuracy or false closures.

## 3. Solver design

The [reference](../slam/graph.py) anchors the first pose and estimates xyz plus yaw. The C++ factor predicts translation in the first node's yaw frame, subtracts the measured translation and wraps the relative yaw residual. Both Jacobian blocks are analytic. The derivative of predicted translation with respect to the first yaw is (predicted y, −predicted x, 0). A numerical check includes headings that cross the wrap boundary. GTSAM uses a tight first-pose prior (σ = 10⁻⁶), Gaussian odometry and one robust weight per whitened loop block. Both robust kernels use scale 4.

Batch Levenberg–Marquardt starts from the raw graph. iSAM2 receives one node and all factors ending there per update, relinearizes every step at threshold 0.001 and performs four empty updates after a loop. The final estimate is scored after the complete stream. This offline experiment leaves flight control and the online SciPy path unchanged.

The [Pose3 adapter](../slam/native_graph.py) lifts the level-frame translations and yaw rotations into body coordinates using odometry tilt at each endpoint. It assigns the yaw standard deviation to all three rotational axes and uses diagonal translation noise. This is a model sensitivity test with inherited roll and pitch. There are no independent roll or pitch observations from 4-DoF ICP. Global SE(3) corrections are interpolated using linear translation and rotation SLERP.

## 4. Cost of replaying a complete graph

The [dedicated profiler](../slam/profile_graph.py) measured 100 fresh solves per implementation and recording. All times are milliseconds. Each link contains the raw trials. Linux process peak resident memory includes loaded libraries. Native process memory excludes the Python caller.

| Flight | Solver | Wall p50 | p95 | p99 | Mean CPU | Peak KiB |
|---|---|---:|---:|---:|---:|---:|
| [eee_03](../results/slam/solver/eee_03-timing.csv) | SciPy | 449.11 | 766.21 | 1015.12 | 504.84 | 66,364 |
| eee_03 | Batch | 1.96 | 2.59 | 4.49 | 2.08 | 8,576 |
| eee_03 | iSAM2 | 3.83 | 4.76 | 6.26 | 3.96 | 8,744 |
| [eee_02](../results/slam/solver/eee_02-timing.csv) | SciPy | 110.47 | 174.26 | 184.01 | 113.34 | 62,404 |
| eee_02 | Batch | 3.22 | 6.05 | 6.34 | 3.80 | 8,556 |
| eee_02 | iSAM2 | 4.23 | 6.70 | 10.05 | 4.72 | 8,648 |

Measurements used a shared i7-13700H with concurrent workloads. Runs were grouped by backend. Parsing, process startup, scan matching and scoring are excluded. C++ starts with parsed factors. SciPy builds sparse numerical differentiation structures inside its timed call. This comparison includes algorithm, stopping rule and implementation differences. The main grid includes separate native timing samples. Neither pass measures online latency per camera frame or flight safety.

The largest node position difference between SciPy and batch was 13.85 mm on eee_03 and 2.51 mm on eee_02. A first regression check assuming 2 mm agreement failed. I checked objective values, yaw differences and solver agreement separately. The regression now allows one tenth of the 15 cm map voxel and 0.001 rad against SciPy, checks cost against the reference and requires both native methods to agree within 0.0001 per component on recorded graphs. This tolerance was selected after inspecting these results.

**Decision.** Keep the current controller and loop gate. Before changing a default, test an independently measured six-axis registration on another site and compare per-update delay on long trajectories.

## Reproduce

Use Ubuntu 24.04, ROS 2 Jazzy, GTSAM 4.2.0, GCC 13, Python 3.12, NumPy 1.26.4, SciPy 1.11.4 and rosbags 0.11.11. From the repository root with the [evaluation environment](../REPRODUCE.md#build-and-replay-ntu-viral) active, the first block needs no raw dataset.

```sh
source /opt/ros/jazzy/setup.bash
sudo apt-get install ros-jazzy-gtsam libboost-all-dev libeigen3-dev libtbb-dev cmake g++
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cmake -S slam/gtsam -B results_local/build -DCMAKE_BUILD_TYPE=Release
cmake --build results_local/build
ctest --test-dir results_local/build --output-on-failure
python -m unittest slam.test_native_graph
python -m slam.profile_graph results/slam/solver/eee_03.json results_local/timing.csv
```

Download [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/) `eee_02` and `eee_03` (Nguyen et al.). The eee_02 ZIP SHA-256 is `198a5f404519d11a663865ba4d4ba07a817e44048b13354f3a0c41c29a8083cb`. Use the archived odometry to keep coverage fixed. Set DATA to the parent of the two extracted folders.

```sh
for seq in eee_03 eee_02; do
    graph="results/slam/solver/$seq.json"
    bag="$DATA/$seq/$seq.bag"
    python -m slam.graph_study "$bag" "results/odometry/$seq.csv" "$graph" "results_local/$seq.csv"
    python -m slam.revisit_audit "$graph" "$bag" > "results_local/$seq-proximity.json"
done
MPLBACKEND=Agg python -m slam.plot_study
```

To regenerate a graph, supply a fresh graph output path in place of the checked-in JSON and add `--sensors PATH_TO_CONVERTED_MCAP_DIRECTORY` to graph_study. Follow the same sensor conversion recipe for both flights. The plot uses the checked-in CSVs and requires Matplotlib. Timing and front-end results can vary with the host.
