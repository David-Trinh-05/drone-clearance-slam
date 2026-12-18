# Speed up all-pairs path-distance matching while preserving first minima

Draft for human review. No PR has been sent.

## Motivation

I compare relative pose errors at different travel distances on UAV trajectories. At 5 m on NTU VIRAL eee_02, the current path filter scans the remaining trajectory for every starting pose. On my host this took a median of 17.93 ms per call over 2,757 poses.

## Change

For finite inputs, search the nondecreasing signed distance errors in batches. Compare the two bracketing candidates and recover the earliest minimizer in a tied run. Keep the subtraction order, the inclusive tolerance boundary and the existing scan for non-finite inputs. Consecutive mode is untouched.

The tradeoff is extra helper code and array allocation. The four-pose case took 0.053 ms instead of 0.025 ms. On the 5 m UAV example the new filter took 1.82 ms with the same 2,537 pairs. These are medians of 20 calls to the filter alone.

## Verification

The patch adds four regression tests. All 150 unit tests passed locally, along with all three upstream smoke scripts and ROS 2 Jazzy TF cases. A separate comparison against d50976e matched all 10,561 cases on NumPy 1.26.4 and 2.5.5. Saved RPE arrays and statistics matched byte for byte across four bundled fixtures. [Reproducer and raw timing data](https://github.com/David-Trinh-05/drone-clearance-slam/tree/main/docs/upstream)

## Disclosure

AI generated the implementation, regression tests and draft text. Measurements were executed locally.
