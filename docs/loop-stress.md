# How much damage can one bad loop do?

On one recorded NTU VIRAL flight, a single **1 m** translation fault pushed mean trajectory RMSE from **9.18 to 27.05 cm** with Cauchy loss. Adding an odometry consistency check caught none of those faults. The same check helped with larger biases, but missed the worst failure on the other flight. I kept it offline.

![Mean trajectory RMSE with Gaussian, Cauchy and gated Cauchy losses on recorded odometry](../media/loop-stress.png)

[Experiment](../slam/loop_stress.py) · [Tests](../slam/test_loop_stress.py) · [eee_02 results](../results/slam/stress/eee_02.csv) · [eee_03 results](../results/slam/stress/eee_03.csv) · [Original solver study](solver-study.md)

## Controlled comparison

The [frozen graphs](../results/slam/solver) contain four accepted registrations on eee_02 and two on eee_03. Both recordings come from the same site in [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/). I changed one measurement **after** registration. The experiment measures the consequence of a biased transform that has already passed the front end. It cannot estimate how often ICP produces such faults.

- Add 0.25, 0.5, 1 or 2 m to one loop in its start frame, at eight horizontal bearings spaced 45° apart. Preserve yaw, height, noise and all other edges.
- Use original odometry and a second condition with the [same artificial drift as before](solver-study.md), ending at (0.50, 0.25, 0.05) m and 0.02 rad. Recompute consecutive measurements for each drift condition.
- Solve each graph independently from its odometry initialization with [4-DoF GTSAM batch LM](../slam/gtsam/main.cpp). Compare Gaussian, block Cauchy (scale 4) and an innovation gate followed by the same Cauchy solver.
- This gives 6 × 4 × 8 × 2 = **384 fault cases** plus four unmodified controls. Three methods give **1,164 rows**. These are repeated interventions on two recordings. The controls preserve existing registration error.

The [evaluator](../odometry/evaluate.py) applies the prism offset, excludes interpolation gaps over 250 ms and fits a separate rigid alignment at fixed scale. Every eee_02 trajectory has 5,146 matched Leica samples and 4,222 continuous one-second pairs. For eee_03 the counts are 2,779 and 2,282. Ground truth enters scoring only. Each CSV includes trajectory RMSE, position error p95 and one-second displacement RMSE in metres.

## What the gate measures

Compose consecutive xyz+yaw increments from the loop start, with initial covariance zero. At each step, propagate independent diagonal increment noise by first-order linearization.

$$P_{k+1}=F_k P_k F_k^T + G_k Q_k G_k^T$$

For a rotated increment with horizontal components $(d_x,d_y)$, $F$ is identity with the first two entries of its yaw column set to $(-d_y,d_x)$. $G$ rotates the horizontal noise by the accumulated heading and leaves z and yaw unchanged. For a loop measurement $z$ and chain prediction $h$, wrap the yaw of $r=h-z$ before scoring.

$$s=r^T(P+R)^{-1}r$$

The gate rejects a loop when the score exceeds the 99th percentile of a four-dimensional chi-square distribution (13.277). I use a linear solve and compare each loop against the odometry chain alone. No other accepted loop influences this decision. This threshold is a reference under a Gaussian independence model. The graph weights are heuristic, and the LiDAR estimates and loop registrations can share errors. A 1% false rejection rate has **not** been established.

## Results at 2 m

Each value is the arithmetic mean of per-trajectory RMSE in centimetres over all bearings and loop edges for that flight and drift. The last column is the largest trajectory RMSE after gating.

| Flight | Added drift | Rejected | Gaussian | Cauchy | Gate + Cauchy | Worst gated |
|---|---:|---:|---:|---:|---:|---:|
| eee_02 | 0× | 19/32 | 52.09 | 21.37 | **13.24** | 36.06 |
| eee_02 | 1× | 19/32 | 52.00 | 21.51 | **13.49** | 39.48 |
| eee_03 | 0× | 5/16 | 66.28 | 35.92 | **32.92** | 78.95 |
| eee_03 | 1× | 4/16 | 67.15 | 36.49 | **34.56** | 80.99 |

**Failure analysis.** The gate rejected 47/96 faults at 2 m and 0/96 at each smaller magnitude. It retained every original loop in the four controls. On recorded eee_02 it caught all eight 2 m biases on edge 5–21 and none on edge 14–71. Longer chains can accumulate enough uncertainty to make the same metric bias look plausible. Edge length, geometry and direction vary together here.

On eee_03 with added drift, edge 26–78 biased by 2 m at 270° scored only **2.97**. The accepted solution reached **80.99 cm RMSE** versus **16.06 cm** with unchanged loops. At 1 m on recorded eee_03, Cauchy and Gaussian averaged 35.26 and 35.25 cm. A graph that can deform to accommodate a bad measurement can leave little residual for the robust kernel to penalize.

**Decision.** Retain the current flight path and gate settings. A useful follow-up would calibrate chain uncertainty on a different site, then test rejection of correct and incorrect registrations labeled independently. These two sequences cannot establish generalization or flight safety.

## Reproduce

From the repository root, the first two commands use the archived CSVs with NumPy, SciPy and Matplotlib. CI checks the numerical covariance Jacobian, the grid, metric coverage, rejection decisions and agreement with the prior controls.

```sh
python -m unittest slam.test_loop_stress -v
MPLBACKEND=Agg python -m slam.plot_stress
```

For full rescoring, follow the [GTSAM build and data instructions](solver-study.md#reproduce). Use the original ROS bags and the committed odometry and graph files. The study ran twice on the same host with byte-identical CSVs. Different numerical libraries can change the last digits.

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for seq in eee_02 eee_03; do
    python -m slam.loop_stress "$seq" "$DATA/$seq/$seq.bag" "results_local/$seq-stress.csv"
    diff -u "results/slam/stress/$seq.csv" "results_local/$seq-stress.csv"
done
```

For a separate evaluation-tool experiment, see [pair selection in evo](upstream/README.md). The stress study uses this project's own trajectory evaluator.
