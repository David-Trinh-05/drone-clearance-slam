# Faster path-distance pairing for evo

**Proposed patch, pending human review.** No PR has been submitted. On the 5 m test for NTU VIRAL eee_02, the proposed filter selected the same 2,537 pairs in a median of **1.82 ms**, down from **17.93 ms**. The original was faster on a four-pose prefix. Timing covers only pose-pair selection.

[Patch with four tests](evo-path.patch) · [Reference source](https://github.com/MichaelGrupp/evo/blob/d50976ebc62cbcc8c962b1137ac02fb7e903b914/evo/core/filters.py#L68) · [Proposed PR text](proposal.md) · [Run checks](verify.sh) · [CI](https://github.com/David-Trinh-05/drone-clearance-slam/actions/workflows/evo-check.yml)

## Why this operation?

For relative pose error (RPE) over metres travelled, equal time intervals can cover different distances. I wanted to compare several distance scales on the same two [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/) recordings used in the [loop study](../loop-stress.md). This tool experiment uses their FAST-LIO2 position estimates independently of the drone's own evaluator.

In `filter_pairs_by_path(..., all_pairs=True)`, evo scans every later pose for each start, selects the endpoint closest to the requested path distance and discards the pair if the absolute error exceeds tolerance. It returns at most one pair per start.

### How the search preserves the first minimum

For each start index i, the signed error `(d[j] - d[i]) - delta` is nondecreasing in j because cumulative distance cannot decrease. A batched binary search locates the first nonnegative error, clamping to the last endpoint if the target is out of reach. Compare that candidate with its predecessor, keeping j strictly greater than i.

A tie can span more than two poses. On cumulative distances `[0, 1, 1, 1, 3]` with a 2 m target, every candidate from index 0 has the same absolute error. Choosing the immediate predecessor of index 4 gives index 3, while NumPy's argmin returns index 1. Whenever the previous candidate ties, a second search finds the first signed error at least as large as the negative minimum absolute error. This recovers the first minimizer even when rounding merges distinct errors.

Both searches retain the original subtraction order. A prototype changed outputs on NaNs. The revised patch falls back to the original scan for non-finite distances, targets or tolerances. Finite paths take O(n log n) work and O(n) temporary space. The fallback remains quadratic. Consecutive mode is unchanged.

## Recorded-path benchmark

[Raw measurements and pair digests](trials.csv) · [Short prefixes](prefixes.csv) · [Benchmark code](benchmark.py)

| Flight | Poses | Distance | Pairs | Original median ms | Proposed median ms | Ratio |
|---|---:|---:|---:|---:|---:|---:|
| [eee_02](../../results/odometry/eee_02.csv) | 2,757 | 1 m | 2,505 | 19.283 | 1.997 | 9.65× |
| eee_02 | 2,757 | 5 m | 2,537 | 17.932 | 1.820 | 9.85× |
| eee_02 | 2,757 | 10 m | 2,494 | 15.451 | 1.612 | 9.58× |
| [eee_03](../../results/odometry/eee_03.csv) | 1,606 | 1 m | 1,498 | 8.135 | 1.016 | 8.01× |
| eee_03 | 1,606 | 5 m | 1,466 | 8.164 | 1.028 | 7.94× |
| eee_03 | 1,606 | 10 m | 1,427 | 8.626 | 1.114 | 7.74× |

The benchmark uses xyz positions and identity orientations. The absolute tolerance is 10% of the target distance. One warm-up and 20 timed calls per implementation alternate call order. Every ordered index list matched on every repetition. The benchmark also compares 1,000 seeded synthetic paths.

For the first four poses of eee_02 the baseline took 0.0246 ms and the patch took 0.0529 ms. The two were close at 16 poses. These prefixes did not reach the 1 m target. The overhead of allocating arrays matters for short inputs. Measurements used a shared i7-13700H, Python 3.12.3 and NumPy 2.5.5. Host load affects timing, so CI verifies pair digests without imposing speed thresholds. The experiment makes no claim about total SLAM runtime.

## Correctness

- [Differential checks](check_pairs.py) compared [10,561 calls](cases.json) on each of NumPy 1.26.4 and 2.5.5. They include exhaustive short paths with zero-length steps, float32 and float64 inputs one representable step either side of an acceptance boundary, consecutive mode and nine non-finite cases.
- [Numerical stress checks](check_extremes.py) compared both modes on float32 and float64 pose sequences, including negative tolerances, subnormal parameters and scales large enough to overflow. The [7,840 calls](extremes.json) matched 6,860 ordered lists and 980 existing exceptions on empty input. These checks suppress numerical warnings and compare exception types and messages. Some inputs overlap the checks above.
- [CLI comparisons](check_rpe.py) ran `evo_rpe` on four bundled examples with the upstream `all_pairs_meters.json` config. This uses a 1 m target and 0.1% relative tolerance. All saved NumPy arrays and stats.json matched byte for byte. The [report](cli.json) lists the matched files and SHA-256 digests of error arrays.
- [Local test record](checks.json) covers both source trees. The original passed 146 unit tests and the patch passed 150. The additional tests cover first minima, an exhaustive reference, an adjacent-float boundary and NaN propagation. Black, Ruff and mypy passed on the patched Python source.

| Bundled fixture | RPE pairs | Translation RMSE, m |
|---|---:|---:|
| TUM | 474 | 0.010887 |
| KITTI | 18 | 0.018593 |
| EuRoC | 11 | 0.090613 |
| ROS bag | 30 | 0.188056 |

### Smoke tests

On both the original and patched versions, the three upstream smoke scripts completed all 112 APE/RPE commands, 12 results commands and 46 trajectory commands. I also ran the trajectory suite under ROS 2 Jazzy. Its 82 commands include the 46 standard commands plus 36 TF checks across ROS 1 bags, ROS 2 bags and MCAP. That makes **206 distinct commands per version**. The [test record](checks.json) includes a digest of the sorted command set. Smoke tests check successful execution. The four targeted comparisons above additionally check numerical outputs.

## Reproduce

Use Python 3.12 on Linux. Run these commands from the drone repository root in a clean shell. The helper extracts two temporary copies of the pinned revision from a local clone, leaving the clone unchanged. It prints the output directory. No external flight bags are needed.

```bash
work=$(mktemp -d)
git clone https://github.com/MichaelGrupp/evo.git "$work/evo"
git -C "$work/evo" checkout --detach d50976ebc62cbcc8c962b1137ac02fb7e903b914
python3.12 -m venv "$work/env"
source "$work/env/bin/activate"
python -m pip install "$work/evo" pytest==9.2.0 numpy==2.5.5 scipy==1.18.1
bash docs/upstream/verify.sh "$work/evo"
```

For all three upstream smoke scripts, append `--smoke` to the last command. The CLI matrix takes several minutes, especially KITTI angular comparisons. Source `/opt/ros/jazzy/setup.bash` before running with that option to include the extra TF cases. The [CI workflow](../../.github/workflows/evo-check.yml) runs the shorter command. Neither the optional Rerun SDK integration nor notebooks form part of these checks.

The patch modifies Michael Grupp's evo files and is distributed under [GPL v3 or later](COPYING). The implementation, tests and proposal were AI-generated. The [upstream guidelines](https://github.com/MichaelGrupp/evo/blob/d50976ebc62cbcc8c962b1137ac02fb7e903b914/CONTRIBUTING.md) require human review and understanding before submission.
