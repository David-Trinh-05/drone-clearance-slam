# When loop closure increases trajectory error

On the original NTU VIRAL `eee_03` odometry, **neither accepted loop improved absolute trajectory error on its own**. Edge 26–78 alone pushed RMSE from 11.71 to 16.03 cm. Adding 32–73 brought it back to 14.38 cm, still above the baseline. On a replay with injected drift, either accepted loop helped.

[Eight measurements in CSV](../results/slam/loop-ablation.csv) · [Experiment code](../slam/loop_ablation.py) · [Accepted candidates and gate statistics](../results/slam/replay-profile.json)

## What changed in the experiment?

I kept the FAST-LIO2 trajectory and ran the LiDAR front end once per input condition. Each run found two loop edges. I then froze the 97 keyframes, odometry constraints, loop measurements and their weights within that condition. The four replays retain neither loop, only the first (A), only the second (B), or both. The solver runs at the original insertion time of each retained edge. No new candidate replaces a removed edge.

The second input adds a linear drift ending at (0.50, 0.25, 0.05) m and 0.02 rad of yaw. The detector selected **different keyframes** on this input. A and B refer to acceptance order within a row group. Comparing B across groups does not isolate the effect of drift on a fixed measurement.

## Results

All errors are in centimetres. The last column measures the RMSE of displacement vectors one second apart. Lower is better.

| Input | Retained edges | ATE RMSE | ATE p95 | 1 s displacement RMSE |
|---|---|---:|---:|---:|
| Recorded | None | **11.71** | 18.42 | 7.00 |
| Recorded | A · 32–73 | 12.54 | 19.06 | 6.97 |
| Recorded | B · 26–78 | 16.03 | 23.94 | 7.02 |
| Recorded | Both | 14.38 | 21.67 | 6.99 |
| Drift injected | None | 19.99 | 31.62 | 7.05 |
| Drift injected | A · 28–75 | 15.15 | 24.54 | 7.00 |
| Drift injected | B · 9–89 | **14.13** | 20.43 | 7.03 |
| Drift injected | Both | 14.33 | 20.69 | 7.02 |

![Absolute error over time comparing each retained subset with the same no-loop reference. The right column includes both constraints.](../media/loop-ablation.png)

The curves show the final corrected trajectories, each rigidly aligned to the Leica reference. Past poses can change when a loop arrives, so a difference before the dashed line is possible. Gaps in reference coverage longer than 250 ms break the line. All eight rows use 2,779 matched reference samples and 2,282 one-second pairs with the same prism correction.

## What this tells us

- **The two original constraints interact.** With no other loop, 32–73 increases RMSE. With 26–78 already in the comparison, retaining 32–73 reduces RMSE. Dropping the worse single edge still leaves the estimate worse than raw odometry.
- **Global and local errors tell different stories.** Across these eight runs, one-second displacement RMSE stays between 6.97 and 7.05 cm while absolute trajectory RMSE spans 11.71 to 19.99 cm.
- **The effect is measurable, the cause is still open.** A worse trajectory score alone cannot establish a false place match. Registration bias, relative constraint weights and the initial odometry may all matter. This is one sequence with synthetic drift in the second condition. A follow-up should vary loop uncertainty with the same pairs and evaluate the choice on a separate sequence.

## Reproduce

Use the [NTU VIRAL download and sensor conversion steps](../REPRODUCE.md#build-and-replay-ntu-viral). The script reads the [archived odometry CSV](../results/odometry/eee_03.csv). There is no need to run FAST-LIO2 again. Leica measurements are used only for evaluation.

From the repository root, with Python 3.12 and the evaluation environment installed, run

```sh
python -m pip install numpy==1.26.4 scipy==1.11.4 rosbags==0.11.11 matplotlib
mkdir -p results_local
OPENBLAS_NUM_THREADS=1 MPLBACKEND=Agg python -m slam.loop_ablation \
  eee_03/eee_03.bag eee_03_sensors results_local/loop-ablation.csv \
  --plot results_local/loop-ablation.png
```

The script checks that replaying both edges recovers the original graph poses and that omitting both preserves the input trajectory. The [repository checks](../portfolio/verify.py) compare the published endpoints with the original replay report. Drop the plot option to run without Matplotlib.
