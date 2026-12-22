# When should a verified loop enter the graph?

Freeze before the first activation replay. This is a new decision rule on previously studied data. The primary inputs are the 188 and 84 search loops from the [deskew study](deskew.md), with the original motion noise model and independent switches. Use the fixed 190 and 77 pairs for sensitivity. Do not retune the rule after seeing trajectory scores.

## Event and rule

Release each accepted measurement (i,j) only at keyframe j+2, when the delayed verifier could have completed. At release compose the estimated pose at i with the projected ICP measurement. Subtract the chain pose at j in the same odometry frame, wrapping yaw. Use this discrepancy as a proposed correction. No reference, future events, sequence duration, injection label or optimized poses enter the rule.

* Single candidate control. Require a translation norm in [0.25,2.00] m and absolute yaw ≤5 degrees. Very small corrections may be unnecessary and large discrepancies may be aliases.
* Primary rule. Admit the current eligible loop only if two other eligible loops released within the previous 12 seconds support it. All three pairs must agree pairwise to within 0.20 m in correction vector and 2 degrees in wrapped yaw. Require six distinct scan IDs, with all three query times separated by at least 2 seconds and all three anchor times separated by at least 2 seconds. Earlier eligible proposals can support a later one even if they were not inserted. Never backfill or remove edges.
* Compare with never, always and the single candidate control. Keep the original loop noise for each included edge. As a count control, draw 32 uniform subsets without replacement of the same size as the primary rule on the four primary cases. Restart NumPy default_rng at seeds 0–31. This control is retrospective.

## Scoring and failure tests

* Compare rigidly aligned Leica prism position RMSE on the same available keyframes as P5.9. A primary success needs no increase over odometry on **each** recorded flight and recovery of at least half of the always-on gain over odometry on **each** original unit-drift flight. Require a positive always-on gain and at least one activation for each unit case. Count zero-edge outcomes as odometry. Report excess error over the better constant action per case.
* Replay the recorded chain and the previous linear unit offset ending at (0.50,0.25,0.05) m and 0.02 rad. Also test half, double, reverse, and a time-linear offset with horizontal component rotated 90 degrees. Add a late onset that starts halfway through and reaches the unit endpoint. Injections change the chain seen by the rule and the solver. Keep the front end, measured edges and original odometry noise bins fixed. Also report the recorded KITTI 00 graph as a cross-platform stress case using the earlier global search archive, with no threshold changes.
* Log decisions, supporting events, earliest activation and final graph profiles. Check prefix invariance and delayed release. Replay graph prefixes at 25%, 50%, 75% and 100% of each primary keyframe count, scoring only available reference positions within each prefix. Test isolated and coordinated false corrections synthetically.

The thresholds are engineering choices. This experiment tests a streaming decision on archived candidates with offline graph optimization. Motion compensation can interpolate between stored samples. No online latency guarantee or automatic PX4 insertion follows.
