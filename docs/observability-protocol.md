# Directional loop information and altitude recovery

Freeze the following choices before scoring new policies. These are repeat measurements on three known [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/) flights. The earlier [pair gate](bounded.md) ignored all pure vertical perturbations. Even nya_01 has already been examined. No flight in this comparison is an independent validation set.

## Geometry

Use all 484 verified matches from the deskewed searches. Keep scan selection, measured relative poses and release delay fixed. The transfer matcher used point-to-point ICP. Estimate local point-to-plane sensitivity at its **projected xyz+yaw measurement**. Do not refit the transform.

Use the anchor's level frame. For a moved query, retain nearest distances below 0.9 m. A normal comes from the smallest eigenvector of the centered scatter of 12 anchor neighbors within 2.5 m. Require a non-collinear patch and smallest eigenvalue at most one tenth of the middle one. Reject absolute plane residuals above 25 cm.

Let D contain the graph's nominal loop standard deviations (0.045, 0.045, 0.05 m and 0.035 rad). Scale each residual Jacobian by D / 0.05 m before averaging its outer product. With fewer than 80 correspondences use zero curvature. For each eigenvalue λ apply gain 0.02 + 0.98 λ / (λ + 0.08). Recombine in the same eigenbasis to get W. The graph receives the full pre-switch information D⁻¹ W D⁻¹. This is a bounded engineering weight. No covariance calibration is claimed.

## Admission

Keep all P5.11 horizontal pairs. Additionally admit a loop when two proposals released within 12 s have four distinct endpoints, at least 2 s spacing on each side, at most 20 cm xyz disagreement and at most 2° wrapped yaw disagreement. Both must have age at least 60 s, correction norm at most 2 m, yaw magnitude at most 5°, absolute z discrepancy at least 15 cm and Wzz at least 0.50. Require their signed z corrections to agree within 8 cm. Only the latest proposal is inserted.

## Comparisons

Use the same independent switches, bounded output (5 cm and 0.25° per keyframe), original motion noise bins and immutable position scoring as P5.11. Compare six policies on each flight.

1. P5.11 pair gate with nominal information.
2. Pair gate with full directional information.
3. Extended gate with nominal information.
4. Extended gate with an isotropic gain equal to trace(W)/4 in standardized coordinates.
5. Extended gate with diagonal W.
6. Extended gate with full W, the proposed rule.

Keep all eight P5.11 perturbations and add a negative vertical ramp ending at −0.50 m. The positive ramp ends at +0.50 m. The generator knows recording length. Estimation sees only released proposals and sensor-based quantities. Fit one rigid transform per emitted trajectory to the available Leica prism positions for scoring.

## Decision

For each flight require a strict reduction in position RMSE relative to P5.11 on the positive vertical ramp, at least one new insertion there, at most 1 cm regression each on recorded and unit drift, and adherence to both step bounds in every profile. All three flights must pass. Report negative vertical drift and the remaining cases separately. To attribute a gain specifically to directional weighting, also require full W to beat both nominal and trace-matched extended gates on the positive ramp on each flight. A successful gate alone cannot establish that claim. Do not change thresholds after scoring.
