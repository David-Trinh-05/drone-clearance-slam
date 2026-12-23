# Replaying directional loop information

[Report](../../../docs/observability.md) · [Predefined criteria](../../../docs/observability-protocol.md) · [Geometry](../../../slam/observability.py) · [Tests](../../../slam/test_observability.py)

## Run the graph study without sensor bags

Use Bash at the repository root with Ubuntu 24.04, ROS 2 Jazzy, GTSAM 4.2 and [native build dependencies](../../../docs/robust-replay.md#check-the-archive-without-raw-recordings). Rebuild the binary for the new yaw-info input format. The test suite includes one resampled scan pair per flight, analytical checks on synthetic surfaces, a direct solution for a coupled x/z constraint and replay of the positive vertical drift cases.

~~~bash
source /opt/ros/jazzy/setup.bash
cmake -S slam/gtsam -B results_local/build -DCMAKE_BUILD_TYPE=Release
cmake --build results_local/build
ctest --test-dir results_local/build --output-on-failure
unset PYTHONPATH
python3 -m venv results_local/observability-env
source results_local/observability-env/bin/activate
python -m pip install numpy==1.26.4 scipy==1.11.4
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m unittest slam.test_observability -v
OUT=results_local/observability
python -m slam.observability_study "$OUT" --workers 4
python -m slam.observability_axes "$OUT"
python -m slam.observability_support "$OUT"
python -m slam.observability_failure "$OUT"
~~~

Use a fresh output folder each time. Compare the six CSVs and decision file to this directory. Numerical differences are possible across builds. To regenerate the figure from committed tables install matplotlib 3.11.2 and run **python -m slam.plot_observability**.

## Rebuild geometry from recorded sweeps

Use the [two EEE bags](../cross/README.md#rebuild-the-front-end) and [Nanyang Auditorium bag](../bounded/README.md#rebuild-the-held-out-front-end) under DATA. Use the committed FAST-LIO2 estimates, graph keyframes and verified matches. Replay uses the same 0.6 m resampling and compensation as the [deskew study](../deskew/). It never re-estimates the matches. If timed returns already exist, omit the final --bag argument and its path.

~~~bash
python -m pip install rosbags==0.11.11
for n in eee_02 eee_03 nya_01; do
    python -m slam.observability_front "$n" results_local/sweeps results_local/curvature \
        --bag "$DATA/$n/$n.bag"
done
python -m slam.observability_study results_local/new-graph --front results_local/curvature
python -m slam.observability_axes results_local/new-graph
python -m slam.observability_support results_local/new-graph --front results_local/curvature
~~~

## Read the evidence

* The flight NPZ files contain **ids** (zero-based i, j), **h** (4×4 normalized curvature matrices, ordered like the released matches), and **anchor** and **query** (the first pair of gravity-aligned scans in metres). The corresponding CSVs contain correspondence counts, ascending eigenvalues, the weakest unit eigenvector and diagonal gains. Eigenvector signs are arbitrary. For display the largest absolute component is made positive. A repeated eigenvalue defines a subspace rather than a unique axis.
* **events.csv** gives one row per candidate per perturbation, including elapsed release time and revisit age in seconds, odometry disagreement, the standardized z gain and supporting query IDs. Empty fields indicate no qualifying support for that branch. The extended gate uses either branch. Both branches may support the same insertion.
* **scores.csv** gives emitted 3D position RMSE and p95 in metres. Extra counts only loops absent from the original horizontal gate. The two step columns measure the maximum correction beyond propagated motion, in metres and degrees per keyframe. Empty first times mean no loops inserted.
* **trace.csv** stores emitted poses and aligned error at each keyframe for pair, extended and full on the recorded, unit, vertical and down cases. Yaw is in radians. Blank errors indicate missing Leica coverage. **components.csv** is a secondary check in the estimate's frame. It fits a single transform from reference to estimate, checks every norm against the logged error and separates the horizontal and z components.
* **support.csv** removes only the Wzz threshold from admission for a post-hoc comparison of loop IDs. It lists the number of geometrically weak candidates, actual and unrestricted insertion counts and the query indices excluded by that threshold.
* **failure.csv** replays four fixed subsets of the two extra nya_01 edges with a shared pre-release reference fit for the post-release columns. This audit targets the published chain only and requires the original query IDs.
* **decision.json** applies the frozen criteria. The directional comparison tests whether full beats extended and scalar on each positive vertical case. A strict difference at numerical precision is weak evidence of a practical improvement.

| Policy | Admission | Standardized weight |
|---|---|---|
| pair | Original horizontal | Identity |
| pair_full | Original horizontal | Full W |
| extended | Horizontal or altitude | Identity |
| scalar | Horizontal or altitude | Identity × trace(W)/4 |
| diagonal | Horizontal or altitude | Diagonal of W |
| full | Horizontal or altitude | Full W |

All policies use independent loop switches and the [same bounded output](../bounded/). See [drift profiles](../activation/#inputs-and-units) for the seven original cases. Vertical adds a time-linear +0.50 m endpoint shift to odometry z. Down reverses this perturbation.

## Source and reuse

Thien-Minh Nguyen and colleagues, [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/), IJRR 2022. [Source recordings](https://huggingface.co/datasets/Yuan-Shenghai/NTU-VIRAL-DATASET/tree/4a1b869551e7baff1eb6157a61c2f5c3e3d5ffbd/sequences). Derived scans, geometry, tables, graphs and [plot](../../../media/observability.png) retain [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). Changes include motion compensation, leveling, surface analysis, perturbation, weighting, optimization, scoring and visualization. The software license applies separately.
