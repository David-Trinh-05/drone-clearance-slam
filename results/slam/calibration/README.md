# Held-out yaw experiment data

[Protocol](../../../docs/calibration-protocol.md) · [Results and replay](../../../docs/yaw-calibration.md)

These are derived measurements and graphs from the [KITTI Vision Benchmark Suite](https://www.cvlibs.net/datasets/kitti/) by Andreas Geiger, Philip Lenz and Raquel Urtasun, *Are we ready for Autonomous Driving? The KITTI Vision Benchmark Suite*, CVPR 2012. Source data and adaptations in this folder are shared under [CC BY-NC-SA 3.0](https://creativecommons.org/licenses/by-nc-sa/3.0/). Changes include scan registration, keyframe sampling, graph construction, projected yaw residuals, injected loop biases, estimated parameters and aggregate statistics. Obtain the original scans, poses and calibration from the [KITTI odometry page](https://www.cvlibs.net/datasets/kitti/eval_odometry.php).

- `model.json` contains the frozen estimates from sequence 06. Its digest identifies the [training graph](../robust/kitti06.json).
- `kitti05.json` and `kitti07.json` store estimated odometry and loop inputs before perturbation. The accompanying CSVs contain individual solves. A clean row leaves measured loops unchanged.
- `*-edges.csv` stores the absolute measured turn rate and signed wrapped error for each odometry interval. `quality.csv` summarizes uncertainty by motion group and sequence.
- `summary.csv` aggregates by sequence, drift setting, solver, fault amplitude and noise model. `max_delta_m` is the largest paired increase over the pooled model. The change in the two separate maxima appears in `decision.json`.
- `distance.csv` reports a supplementary check of accumulated yaw uncertainty on overlapping reference path segments. This check does not affect the primary decision.
- `failure.csv` splits the KITTI 07 switch objective into pose, loop and prior terms for the unmodified control and all eight 2 m bearings.
