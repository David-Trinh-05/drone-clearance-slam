# Reproducing the loop robustness study

[Read the findings](robust-transfer.md) · [Browse the archived inputs and scores](../results/slam/robust/)

## Check the archive without raw recordings

Use a Bash shell in the repository root. I used Ubuntu 24.04, ROS 2 Jazzy, GTSAM 4.2.0, GCC 13.3 and Python 3.12. The first block builds the solver and checks the archived results, Jacobians and selected graph replays. Plotting is optional.

```bash
sudo apt-get install cmake g++ make ros-jazzy-gtsam libboost-all-dev libeigen3-dev libtbb-dev python3-venv
source /opt/ros/jazzy/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
cmake -S slam/gtsam -B results_local/build -DCMAKE_BUILD_TYPE=Release
cmake --build results_local/build
ctest --test-dir results_local/build --output-on-failure
unset PYTHONPATH
python3 -m venv results_local/robust-env
source results_local/robust-env/bin/activate
python -m pip install numpy==1.26.4 scipy==1.11.4
python -m unittest slam.test_robust slam.test_native_graph slam.test_loop_stress -v
python -m pip install matplotlib==3.11.2 contourpy==1.3.2
python -m slam.plot_transfer
```

The tests check all 4,136 main rows, the 132-row sensitivity grid, 16 original loop scores and all 200 summary rows. They also re-solve selected cases for all five graphs. Full trajectory rescoring needs the references below. The figure command writes two images under `media/`.

## Inputs and coordinates

Keep the input directory separate from the result CSVs. The raw recordings and pose references remain with the dataset providers. Follow their terms and cite their work. Use a writable `DATA` directory for graph and reference caches.

| Source | Files under DATA | Preparation |
|---|---|---|
| [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/) | `eee_02/eee_02.bag`, `eee_03/eee_03.bag` | Read `/leica/pose/relative` for scoring. Use the committed FAST-LIO2 output and [recorded graphs](../results/slam/solver/). To redo registration follow the [original study](solver-study.md#reproduce). |
| [KITTI odometry](https://www.cvlibs.net/datasets/kitti/eval_odometry.php) | `dataset/sequences/06/{times.txt,calib.txt,velodyne/*.bin}` and `dataset/poses/06.txt` | Use sequence 06 from the [Velodyne](https://s3.eu-central-1.amazonaws.com/avg-kitti/data_odometry_velodyne.zip), [calibration](https://s3.eu-central-1.amazonaws.com/avg-kitti/data_odometry_calib.zip) and [pose](https://s3.eu-central-1.amazonaws.com/avg-kitti/data_odometry_poses.zip) archives. I extracted just the 1,101 sequence scans using ZIP range reads. Apply KISS-ICP's KITTI scan correction. Convert camera poses to Velodyne with inverse(Tr) × pose × Tr. |
| [Newer College multicamera](https://ori-drs.github.io/newer-college-dataset/multi-cam/) | `math.bag`, `math.csv` | From [Maths Institute collection 3](https://huggingface.co/datasets/ori-drs/newer_college_dataset/tree/c9e5403ac30a1ae35f66e3eff0bcb73ea7427cc3/2021-ouster-os0-128-alphasense/collection%203%20-%20maths%20institute) rename `2021-04-07-13-55-18-math-medium.bag` and `ground_truth/gt_state_medium.csv`. Transform [base poses](https://ori-drs.github.io/newer-college-dataset/ground-truth/) with the [base-to-Ouster offset](https://github.com/ori-drs/halo_description/blob/650f40096896423b49585804069309dfff370db8/urdf/halo.urdf) (−0.059, 0, 0.051) m rotated by each attitude. |
| [TUM RGB-D](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/file_formats) | `rgbd_dataset_freiburg1_room/{groundtruth.txt,depth.txt,depth/*.png}` | Extract [fr1/room](https://webshare.cvg.cit.tum.de/g/rgbd/dataset/freiburg1/rgbd_dataset_freiburg1_room.tgz). Unproject every fourth pixel in both directions with Freiburg 1 intrinsics (517.3, 516.5, 318.6, 255.3) and depth scale 5,000. Use a pinhole approximation with no lens correction. Convert optical xyz to forward-left-up (z, −x, −y) in scans and orientations. |

SHA-256 values for matching external inputs follow. The KITTI scan digest covers concatenated binary files in filename order.

```text
7bc678c1c91ec63096dc8d7119914d0d43161258912c52f6de1a19f2556d30e1  KITTI 06 scans
fa45d2bbff828776e6df689b161415fb7cd719345454b6d3567c2ff81fa4d075  KITTI calib.zip
a969190799bb3fc4a15f5f0675b1ee6b7067292599b3269bdafc1e5ba883b9e1  KITTI poses.zip
d8569b30c59ea3a27cc5d0fc9d640010388f1b6bf2f0959c56a1f8dcd9174ad4  math.bag
08d57f11e67b38807f58875d0cf1d87daec17134d953663fdf2930bbd44c65dc  math.csv
5ace47a1d2e53696bc939a84999293a04a7226958e848a609666691fd3cc38da  rgbd_dataset_freiburg1_room.tgz
```

## Regenerate the external graphs

Skip this section when rescoring frozen graphs. [KISS-ICP](https://github.com/PRBonn/kiss-icp) supplies the sensor odometry for these three sequences only. The [reader](../slam/transfer_data.py) processes every scan with one registration thread. For Maths I sample every fourth row and second column on `/os_cloud_node/points` before voxelization, normalize point times and enable deskewing. I limited Maths to 20 iterations, convergence criterion 0.001 and eight points per voxel to bound runtime. The other two use 60 iterations without per-point deskewing.

| Input | Frames | Voxel (m) | Range (m) | Keyframe stride | Search radius / min travel (m) | Candidates / ICP attempts / accepted |
|---|---:|---:|---|---:|---|---|
| kitti06 | 1,101 | 0.60 | 2–80 | 10 | 8 / 100 | 28 / 4 / 4 |
| math | 1,770 | 0.45 | 0.8–40 | 10 | 4 / 25 | 11 / 3 / 3 |
| room | 1,360 | 0.055 | 0.3–5 | 15 | 1 / 3 | 61 / 35 / 3 |

The [loop builder](../slam/transfer_loops.py) finds the closest eligible previous keyframe at least eight seconds away. It visits candidates in increasing odometry distance, separates accepted end times by at least four seconds, and stops at four loops. It runs 6-DoF point-to-point ICP with an odometry seed, at least 80 inliers per iteration, 24 iterations maximum and at least 40% overlap in each direction within 1.5 voxels. Candidate ordering uses the whole path, so this is an offline procedure.

Projection removes the estimated tilt on both sides of the relative rotation and uses the starting tilt to transform translation. The graph yaw axis is the initial sensor frame's z axis. No independent gravity alignment is available for these external trajectories. A 4-DoF graph cannot correct roll or pitch drift. The external chain uses diagonal standard deviations (0.06, 0.06, 0.058, 0.03) and loops use (0.045, 0.045, 0.05, 0.035) in metres and radians. These fixed weights make a controlled comparison possible but do not model different speeds or keyframe spacings.

```bash
export DATA=/path/to/inputs
python -m pip install numpy==1.26.4 scipy==1.11.4 rosbags==0.11.11 kiss-icp==1.3.0 pillow==13.0.0
for seq in kitti06 math room; do
  python -m slam.transfer_data "$DATA" "$seq" "$DATA/$seq.npz"
  python -m slam.transfer_loops "$seq" "$DATA/$seq.npz" "$DATA/$seq.json"
done
```

## Score and compare

To use the archived graphs directly, copy `results/slam/robust/{kitti06,math,room}.json` into DATA. This route requires the three sets of external reference files with KITTI calibration and timestamps, the two NTU bags and `rosbags==0.11.11`. The three external raw scan collections and KISS-ICP are unnecessary for this route. Keep DATA set to the input directory. Run the following in the same shell as the build.

```bash
python -m pip install rosbags==0.11.11
OUT=results_local/robust
mkdir -p "$OUT"
for seq in eee_02 eee_03; do
  python -m slam.robust_study "$DATA" "$seq" "$OUT/$seq.csv" --bag "$DATA/$seq/$seq.bag"
done
for seq in kitti06 math room; do
  cp "$DATA/$seq.json" "$OUT/"
  python -m slam.robust_study "$DATA" "$seq" "$OUT/$seq.csv"
done
python -m slam.robust_report "$OUT" --references "$DATA"
python -m slam.yaw_sensitivity "$DATA" "$OUT/yaw.csv"
wc -l "$OUT"/*.csv
```

Expect 1,032, 520, 1,032, 776 and 776 data rows in sequence order, plus one header per file. The report also emits `summary.csv` and `loops.csv`. In the audit I project the relative reference pose using the same estimated tilts as ICP to isolate errors in the graph measurement. Blanks indicate unavailable quantities. NTU has no independent orientation reference for that audit.

To compare a same-host replay at stored precision, omit the final two timing fields. Different compilers, CPU instructions and front-end versions may change numerical values or which loops pass the overlap test.

```bash
for seq in eee_02 eee_03 kitti06 math room; do
  diff <(cut -d, -f1-19 "results/slam/robust/$seq.csv") <(cut -d, -f1-19 "$OUT/$seq.csv")
done
```
