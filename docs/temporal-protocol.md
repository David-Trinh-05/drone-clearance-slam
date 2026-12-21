# Temporal loop verification protocol

## Development and transfer

I inspected KITTI 05 and 07, including the known 66–92 lookalike. Requiring 40% upright coverage on three of four scans lost clean edge 54–130 on a turn. I reduced this to 30% on those recordings. Their results are regression checks. The [previous geometric gate](geometry-protocol.md) and yaw weights stay fixed. KITTI 00 is the new transfer recording. Freeze this protocol and [temporal verifier](../slam/temporal_gate.py) before examining 00 results. No threshold tuning on 00.

## What counts as a match

Use the [same candidate generator](../slam/geometry_candidates.py), KISS-ICP settings and projected 4-DoF graphs as in the geometric study. Report nearby searches and deliberately retrieved distant lookalikes separately, including failures at initial ICP. Only ICP survivors enter the five-way comparison. Score relative translation ≤ 0.50 m and absolute wrapped yaw ≤ 3° jointly. Ground truth is for scoring only.

Lift the level-frame proposal to a sensor-to-sensor SE(3) using estimated endpoint tilts. Wait for j+2. For each of j−2, j−1, j+1 and j+2, propagate the proposal by measured local odometry. Match against the nearest predicted historical viewpoint among i−3 through i+3, clipped at the beginning of the recording. Several observations can share an anchor. Require i ≥ 1, j−i ≥ 6 and j+2 available so the two windows are disjoint and both gates have context. Before the deadline keep pending, at the recording boundary reject unsupported pairs and report them separately.

1. **ICP** keeps the original registered proposal.
2. **Geometry** uses the frozen adjacent-scan gate alone.
3. **Temporal** requires at least three coverage votes. Each scan needs 80 upright planar points per side, with absolute vertical normal component ≤ 0.5. At least 30% must correspond within 0.9 m and 30° unsigned normal agreement in both directions.
4. **Both** requires geometry and temporal coverage.
5. **Motion** further requires three votes passing an SE(3) cycle check. Run the original point-to-point ICP on each supporting pair seeded by the prediction. Require the relative correction to be ≤ 0.35 m and ≤ 2° in full 3D. Failed registrations lose their vote. Keep the original loop unchanged or drop it.

## Decision and secondary checks

On 05 and 07 require the final policy to retain 5/5 clean loops, reject 40/40 injected 2 m shifts, reject 66–92 and retain at least 95% of accurate nearby registrations with full context, pooled over those two routes. On 00 measure that same 95% target separately. Require fewer inaccurate acceptances than geometry across the fixed near and forced sets with full context and no increase in either set. Report each count and the total including boundaries. If the baseline makes no such mistakes, improvement is unproven. A pass supports further offline work only. Report any miss without changing the rule.

Repeat the original [fault grid](geometry-protocol.md) with five policies and two backends, no additional drift, motion-based yaw weights and unchanged odometry. Report trajectory errors and remaining loops, including zero-loop cases. Check the incremental effect of motion separately. Compare against the previous exploratory single-pair upright test on candidate registrations as a diagnostic. Measure wall time with cold per-proposal maps, resident input scans and one numerical thread. Report the delay to j+2 separately. Repeated scans and overlapping queries are correlated. These are car recordings and simulated faults.
