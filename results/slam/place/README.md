# Place recognition data

[Analysis](../../../docs/place-recognition.md) · [Protocol](../../../docs/place-protocol.md) · [Implementation](../../../slam/place_index.py)

## Inputs and outputs

- `NN-features.npz` holds sampled timestamps, maximum-height images and radial-height histograms for one drive. The index uses only these fields. `NN-reference.npz` stores separate timestamps, positions and xyzw quaternions in the LiDAR sensor convention for evaluation.
- `examples.npz` contains eight sampled scans keyed by route and keyframe index for the three known aliases and the 08 reverse revisit. Index j refers to Velodyne frame 10j.
- `queries.csv` has one row per eligible query and method. The closest reference and its 3D distance determine whether a revisit exists. A first hit of 0 means no match in the ranked list. The context method ranks only its 20 shortlisted candidates. Other methods rank the entire eligible history. Scores use cosine similarity or negative Euclidean distance for the ring key. Only the context method uses the acceptance threshold.
- `summary.csv` includes Recall@1/5/10, hits within the first 20 and yaw errors on correct first matches. The ring key's hits at 20 measure the shortlist ceiling. `aliases.csv` reports the ranks of three specific distractors. Distances here are reference separations, distinct from the earlier fitted-transform errors.
- `calibration.json` records the 06 cutoff. `operating.csv` includes accepted errors on queries with no revisit. `decision.json` applies the precommitted rule. `history.csv` contains a separate exploratory test. Support is a list of earlier query indices.
- `registration.csv` gives seed values and ICP outcomes. Empty errors mean registration failed. `poses.csv` counts ICP survival, wrong places passing and accurate poses. Its median translation error is conditional on passing ICP.
- `timing.csv` has one construction time per sampled query with history and the median of three timed calls per lookup method in rotating order. Run timings separately from the deterministic replay.

## Full replay

Use the [KITTI odometry](https://www.cvlibs.net/datasets/kitti/eval_odometry.php) training split under its [dataset terms](https://www.cvlibs.net/datasets/kitti/). Under DATA, place the extracted calibration, times and Velodyne files in `dataset/sequences/NN/` and the poses in `dataset/poses/NN.txt`. Use 00, 05, 06, 07, 08 and 09. Only `velodyne/000000.bin`, `000010.bin`, `000020.bin` and subsequent multiples of ten are read. I reused the earlier sampled clouds for 00/05/06/07. I checked the ZIP member CRCs for the new keyframes. SHA-256 over their concatenated bytes in ascending frame order gives

```text
08  408 scans  51d245ecbad38cbb0e8074493a0934c174c6fcac12158b280b718e34a44e1c09
09  160 scans  66cf6f4ba94e4663279c433ae14bbaa3757ffa10979a1fbb5fa8add2946913c9
```

From the repository root, set DATA to the parent of `dataset/` and run in a Python 3.12 environment. Choose fresh output folders for separate runs.

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
python -m pip install numpy==1.26.4 scipy==1.11.4 kiss-icp==1.3.0
python -m slam.place_data "$DATA" results_local/place-scans results_local/place-data --sample
bash slam/replay_place.sh results_local/place-full results_local/place-scans
python -m slam.place_timing results_local/place-scans results_local/place-timing.csv
```

The script uses archived descriptors and scores the generated points for ICP. To also rank newly built features and recompute all reference labels, run the commands below. Pose files never enter descriptor construction.

```bash
python -m slam.place_study results_local/place-new --features results_local/place-data
python -m slam.place_registration results_local/place-new results_local/place-scans --features results_local/place-data
python -m slam.place_report results_local/place-new
diff -u results/slam/place/decision.json results_local/place-new/decision.json
python -m pip install matplotlib==3.11.2 contourpy==1.3.2
python -m slam.plot_place
```

## Attribution

Andreas Geiger, Philip Lenz and Raquel Urtasun, *Are we ready for Autonomous Driving? The KITTI Vision Benchmark Suite*, CVPR 2012. The [source dataset](https://www.cvlibs.net/datasets/kitti/), derived data here and [figure](../../../media/place-recognition.png) are shared under [CC BY-NC-SA 3.0](https://creativecommons.org/licenses/by-nc-sa/3.0/). Changes include subsampling, range filtering, voxelization, sensor-frame conversion, descriptor extraction, scoring, registration and visualization.
