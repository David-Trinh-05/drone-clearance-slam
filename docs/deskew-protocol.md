# Does compensating motion within an Ouster sweep help?

Freeze before comparing corrected results. Use both familiar NTU VIRAL flights from the [transfer test](cross-dataset.md). Keep FAST-LIO2 odometry, keyframe times, extrinsics, graph weights, switches, reference mask, alignment and thresholds unchanged. No new sensor data or tuning. This is an offline diagnostic.

## Primary paired test

* Recover the 190 and 77 accepted measurements from the [previous archive](../results/slam/cross/). Recompute the original grid initialization on uncorrected clouds with the saved yaw. Verify raw fitted measurements against the archive. Use this same transform to initialize every variant. Hold the pair IDs, graph membership and **individual returns** fixed using the original 0.6 m voxel representatives.
* Transform individual points to the body frame at scan end using recorded body poses interpolated at the point times. Use linear translation and quaternion SLERP. Compare raw, translation only, rotation only and both. No extrapolation or odometry gap above 0.25 s anywhere in a sweep. Keep the raw scan on invalid coverage and count it. On an ICP failure retain the original measurement, flag it and report coverage.
* The primary result is the change in rigidly aligned Leica prism position RMSE from raw to both on the unperturbed graph. Call this a consistent improvement only if RMSE falls on **both** flights with every fit available. Separately check whether it beats odometry alone. Also replay the P5.7 graph-only drift perturbation. Do not pool flights.
* As a diagnostic compare the magnitude of relative prism displacement from each projected constraint with the Leica endpoint separation, excluding missing endpoints. This scalar cannot certify orientation or a full relative pose. Stratify by the larger within-sweep body speed of the pair, split at 1 m/s.

## Secondary system test

Rebuild 0.6 m voxels **after** compensation from the same in-range returns. Rerun retrieval, grid search, ICP, geometry, voting and SE(3) consistency. Score all retained constraints and report changes in pair membership, coverage, known 8 m precision and trajectory RMSE. Also replay revoxelized points with the original pairs and seeds to separate resampling effects from downstream decisions.

No reference positions enter compensation or candidate selection. Neither a reduction under injected drift nor an improvement on a single flight will establish general transfer. These estimates share the odometry used by the graph and are not independent observations.
