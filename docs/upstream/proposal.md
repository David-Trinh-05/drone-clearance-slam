# Speed up all-pairs path-distance filtering while preserving first matches

Draft for human review. No PR has been sent.

## Motivation

I am evaluating recorded UAV trajectories at several travel distances. The current all-pairs path filter computes every remaining distance for every starting pose. For 2,757 poses on NTU VIRAL eee_02, the 5 m filter took a median of 25.09 ms per call on my test host.

## Change

Use batched binary search for the first endpoint at or above the target distance, compare its predecessor, and resolve tied runs to the earliest valid endpoint. Keep the comparison in the original subtraction order and leave consecutive mode unchanged. The tradeoff is additional array operations and more code to handle ties.

## Verification

On that 5 m case the proposed filter took 2.79 ms and returned the same 2,537 pairs. All six recorded-path configurations and 1,000 randomized paths matched the original index lists. The [benchmark and exact commands](README.md) cover the filter in isolation. Two unit tests cover plateaus, midpoint ties, large targets, and comparison to exhaustive search. All 148 unit tests and targeted path-distance RPE checks on four bundled datasets passed. A full upstream smoke sweep is still unverified.

## Disclosure

The implementation, regression tests and this draft were AI-generated. The measurements were run locally.
