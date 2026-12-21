# Geometric loop verification data

[Findings and replay](../../../docs/geometric-verification.md) · [Protocol](../../../docs/geometry-protocol.md) · [Frozen graph inputs](../calibration/)

- `kitti*.npz` contains estimated poses, timestamps and a subset of voxelized keyframe scans for the five original loops and the 66–92 example. Use the full processed sequences to regenerate the candidate search.
- `*-checks.csv` stores the 195 individual measurements. Angles in column names ending in `_deg` are in degrees. Coverage is the smaller directed fraction. A probe that exits early can leave later diagnostics at zero. The two error fields and the accuracy label use the reference only after the decision.
- `*-solves.csv` stores trajectory results. Each clean row uses all original proposals. Other rows modify one proposal. `loops` counts surviving loop factors. ATE uses rigid alignment and RPE uses pairs one second apart within 0.15 s.
- `summary.csv` compares each policy with its matched unchanged cases. Maxima are per policy. `decision.json` applies the frozen rule to the switch backend.
- `candidates.csv` records the 144 search queries. XYZ and yaw (radians) describe projected measurements. Unsuccessful ICP registrations have no reference label.
- `structure.csv` gives the exploratory surface check for 78 registrations and 195 grid measurements. `confusion.csv` counts errors among evaluated rows. The combined check requires both `verified` and `wall_pass`.
- `timing.csv` gives wall and CPU time per verification in milliseconds.

The processed scans, measurements, tables and [figure](../../../media/geometry-gate.png) derive from [KITTI odometry](https://www.cvlibs.net/datasets/kitti/eval_odometry.php) by Andreas Geiger, Philip Lenz and Raquel Urtasun, *Are we ready for Autonomous Driving? The KITTI Vision Benchmark Suite*, CVPR 2012. [Source terms](https://www.cvlibs.net/datasets/kitti/) · [CC BY-NC-SA 3.0](https://creativecommons.org/licenses/by-nc-sa/3.0/). Adaptations under the same licence include downsampling, registration, projection, neighbourhood alignment, injected faults, graph optimization, scoring and visualization.
