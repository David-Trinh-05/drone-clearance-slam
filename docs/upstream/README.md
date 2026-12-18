# Faster path-distance pairing for evo

**Local proposal, unsubmitted.** I tested a [patch with two regression tests](evo-path.patch) against [MichaelGrupp/evo at d50976e](https://github.com/MichaelGrupp/evo/tree/d50976ebc62cbcc8c962b1137ac02fb7e903b914). This page documents a separate tool experiment on the same FAST-LIO2 trajectories used in the [loop study](../loop-stress.md). It changes no dependency of the drone stack.

## Why this operation?

When evaluating drift over **metres travelled**, the same pair of timestamps can span very different distances on fast and slow flight segments. The path filter used by evo's relative pose error metric selects endpoints by accumulated distance. I wanted to repeat that selection at several scales while preserving exactly which poses are measured.

In `filter_pairs_by_path(..., all_pairs=True)`, the original implementation scans the entire remaining path for each start. It keeps the closest later endpoint if the distance error is within tolerance. The proposal uses a vectorized binary search on monotone cumulative distances, reducing worst-case work from quadratic to O(n log n) on finite paths. It retains the original subtraction order, compares the two bracketing candidates and searches backwards for the first equal minimum on plateaus. That last step matters when a vehicle stops or multiple errors round to the same value. Consecutive mode is unchanged.

## Recorded-path results

I used the xyz columns of [eee_02](../../results/odometry/eee_02.csv) and [eee_03](../../results/odometry/eee_03.csv). Orientations are identity because this filter reads only translation. For each distance, the absolute tolerance was 10% of the requested distance. I compared the entire ordered index lists on every call. **All six matched**, as did 1,000 seeded synthetic paths including stationary intervals.

| Flight | Poses | Distance | Pairs | Original median ms | Proposed median ms | Ratio |
|---|---:|---:|---:|---:|---:|---:|
| eee_02 | 2,757 | 1 m | 2,505 | 25.392 | 2.765 | 9.18× |
| eee_02 | 2,757 | 5 m | 2,537 | 25.089 | 2.790 | 8.99× |
| eee_02 | 2,757 | 10 m | 2,494 | 23.255 | 2.669 | 8.71× |
| eee_03 | 1,606 | 1 m | 1,498 | 11.302 | 1.687 | 6.70× |
| eee_03 | 1,606 | 5 m | 1,466 | 11.981 | 1.435 | 8.35× |
| eee_03 | 1,606 | 10 m | 1,427 | 11.587 | 1.343 | 8.63× |

[Raw trials and pair digests](trials.csv) · [Benchmark](benchmark.py) · [Draft for review](proposal.md)

Timings include the path filter only. Each implementation ran once to warm up and 20 timed calls per condition with alternating call order. I used Python 3.12.3, NumPy 2.5.5 and a shared i7-13700H. Host load affects timings. The ratios say nothing about end-to-end SLAM speed or accuracy. Small paths may see little benefit.

## Checks

- Upstream unit files `test/test_*.py` passed on the original revision (146 tests) and on a clean checkout with the patch (148 tests). Black and Ruff passed on both edited files.
- The four `evo_rpe` commands below produced identical printed statistics before and after patching. Translation RMSE was 0.010887 m on TUM, 0.018593 m on KITTI, 0.090613 m on EuRoC and 0.188056 m on the example ROS bag. These are evo's bundled fixtures. The CLI configuration uses a narrower tolerance than the timing study.
- The separate, unrestricted upstream smoke sweep was interrupted during the baseline run. Only the unit files and the targeted CLI comparisons above are claimed.

## Reproduce

Start at the drone repository root in a fresh shell. The commands use a temporary clone. No flight bags are needed.

```bash
set -e
work=$(mktemp -d)
git clone https://github.com/MichaelGrupp/evo.git "$work/evo"
git -C "$work/evo" checkout --detach d50976ebc62cbcc8c962b1137ac02fb7e903b914
python3.12 -m venv "$work/env"
source "$work/env/bin/activate"
python -m pip install -e "$work/evo" pytest numpy==2.5.5
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
cp "$work/evo/evo/core/filters.py" "$work/original.py"
check_evo() (
    cd "$work/evo"
    python -m pytest -q test/test_*.py
    cd test
    config=cfg/ape_rpe/all_pairs_meters.json
    evo_rpe tum data/fr2_desk_groundtruth.txt data/fr2_desk_ORB.txt -c "$config"
    evo_rpe kitti data/KITTI_00_gt.txt data/KITTI_00_ORB.txt -c "$config"
    evo_rpe euroc data/V102_groundtruth.csv data/V102.txt -c "$config"
    evo_rpe bag data/ROS_example.bag groundtruth S-PTAM -c "$config"
)
check_evo
git -C "$work/evo" apply "$PWD/docs/upstream/evo-path.patch"
check_evo
python docs/upstream/benchmark.py "$work/original.py" "$work/trials.csv"
```

The patch modifies Michael Grupp's evo files and is distributed under [GPL v3 or later](COPYING). The patch and tests were generated with AI. Human review and understanding are required before submission under the [upstream contribution guidelines](https://github.com/MichaelGrupp/evo/blob/d50976ebc62cbcc8c962b1137ac02fb7e903b914/CONTRIBUTING.md).
