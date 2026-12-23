# Reserved-return height check · evaluation plan

Frozen before inspecting any SBS scores. Development uses the previous three
NTU VIRAL flights, including the known failures on nya_01. The one new
flight is sbs_02. Keep the first completed replay, including a negative or
uninformative result. No tuning on SBS.

## Hypothesis and decision

Require separate support for the measured height on **both** members of
a vertical pair. Apply the check before inserting a proposal into vertical
history. Preserve the horizontal pair route, release delay, full information
matrix and output limiter. Reject missing or ambiguous votes. The check
cannot add a factor without the prior vertical criteria. Compare against
the original pair baseline, pair with full weights, the previous full
vertical policy and a diagnostic veto on the current measurement alone.

Use return indices excluded by final voxel selection on the same deskewed
sweep. Level using estimated tilt. Select horizontal patches using 12
neighbors, radius at most 1.5 m, second eigenvalue above 1e-5, smallest at
most 12% of the second and absolute vertical normal component at least 0.9.
Match mutual XY neighbors within 30 cm using the tested chain's relative
XY and yaw. Neither the fitted transform nor predicted Z selects matches.
Count differences within 7.5 cm of each occupied 2.5 cm bin center.
Require at least 30 votes and at least 1.25 times the strongest alternative
20 cm or more away. Accept a measured Z within 8 cm of the winning median.
This shares the sensor, deskew and pose estimates. It cannot establish
statistical independence.

## Endpoints

Use the nine profiles and emitted, rigidly aligned prism position RMSE
from the [previous evaluation](observability.md). The upward 50 cm ramp
is primary. Report the downward ramp separately. Each flight must

- keep recorded and unit errors within 1 cm of the unweighted pair baseline,
- add a vertical factor beyond horizontal pairs on the upward ramp and
  strictly improve upward RMSE over that baseline,
- respect the existing per-step limits for all profiles.

No extra upward factor is inconclusive for vertical recovery and cannot
pass. Require both problematic insertions (140–219 and 144–221) absent
on recorded nya_01. Report development and new-flight outcomes separately.
Require all of these conditions before recommending a change. Do not use
reference coordinates for admission. The two ramps modify graph inputs
after scan matching and do not model a full odometry failure.
