# Geometric verification protocol

This protocol and [the verifier](../slam/geometric_gate.py) are frozen after an exploratory translation sweep on KITTI 06. All four original edges and 32 perturbations of 0.25 m passed there. All 96 perturbations at 0.5, 1 and 2 m were rejected. I used 05 and 07 in the [yaw study](yaw-calibration.md) and know their backend failures. They are separate from gate development, but are familiar sequences. No threshold adjustments after this commit.

## Decision before graph insertion

Use the graph's xyz and relative yaw at the proposed registration. For endpoints i and j, construct local maps from i−1, i+1 and j−1, j+1, excluding both center scans. Keep points within 35 m, voxelize at 0.55 m and use local odometry only to bring each neighbour into its own endpoint's yaw frame. Require disjoint windows. Reject if context is missing. This introduces a one-keyframe lookahead on the query side.

Require at least 100 points per map and at least 40% bidirectional overlap within 0.9 m. Run a point-to-plane fit with Huber weighting (0.1 m), ten-point planar neighbourhoods, at least 80 correspondences and at most 12 steps. Reject poor conditioning below an eigenvalue ratio of 0.002 after scaling yaw at 10 m. Reject a final correction above 0.30 m or 2°, or a final step of at least 0.02 in the scaled coordinates. Keep the original factor unchanged if it passes. The probe never supplies a replacement measurement. The reference poses are for scoring only.

## Primary test

Reuse the frozen 05 and 07 graphs and the [previous motion-model switch backend](yaw-calibration.md) at zero injected drift. Compare unchanged graph, simple center-scan overlap recheck (both directions at least 40% within 0.9 m), and adjacent-scan verification. For each graph score an unmodified control plus one corrupted edge per case. Perturb local horizontal translation by 0.25, 0.5, 1 or 2 m at eight bearings, leaving every other factor unchanged. Include ±2°, ±5° and ±10° yaw faults separately. Repeat with Dynamic Covariance Scaling as a secondary check. Report clean, mean and maximum ATE RMSE and one-second RPE. Compare the same interventions and score the actual remaining graph even when no loop survives.

To recommend further evaluation beyond offline replay, require all five original loops to survive, at least 90% rejection of 2 m faults on each route and lower mean and maximum 2 m ATE than the unchanged switch backend on both routes. Report the known 07 edge 2–107 at 225° separately. Distinguish sensitivity to an injected change from actual correctness against a pose reference.

## Additional candidate audit

Evaluate every eligible nearest previous keyframe before the old cap and cooldown (8 m radius, 8 s separation, 100 m travel). Also query every fourth ending keyframe for the most similar earlier radial-height histogram at least 30 m away in odometry with the same separation and travel rules. Give distant pairs the relative heading but initialize translation at zero to simulate place confusion. Use the prior point-to-point ICP and overlap test first. Record how many fail before the new check.

For registrations passing the original ICP test, compare the proposed relative measurement with the relative reference pose projected with the same endpoint tilts. Count a measurement as accurate only within both 0.50 m translation and 3° yaw. Report accepted inaccurate and rejected accurate measurements separately for nearby and distant proposals. A deliberately retrieved distractor is not an observed natural false positive. Samples share scans and locations, and the KITTI recordings do not establish flight safety.
