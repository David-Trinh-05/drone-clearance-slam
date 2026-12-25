# Adaptive vertical verification · evaluation plan

Freeze this plan and [the equations](../slam/adaptive.py) before inspecting any sbs_01 trajectory scores. Development uses eee_02, eee_03, nya_01 and sbs_02. The new flight is sbs_01 from the same dataset and site as sbs_02. Keep the first completed run and report failures. No adjustment on the new flight.

## Candidate

Preserve horizontal admissions, their original transforms and full directional weights. On additional vertical edges keep the original two-proposal consensus, including the geometry and correction checks. Apply the new height check to the **current** proposal. The earlier supporting proposal need not pass a separate height check. The [previous ablation](height.md) motivated this choice.

Use the existing reserved points and modal height. Estimate a local spread using a 2 cm floor, 1.4826 times the within-band median absolute deviation, the leave-one-sector-out jackknife of the median over occupied 45° sectors, 5 cm times runner/support and 4 cm divided by occupied sector count. Sum squared terms. Use the nominal 5 cm ICP Z scale divided by the square root of Wzz. Keep the 30-vote and 1.25 dominance requirements. Reject gaps larger than twice the root sum of variances, capped at 13 cm. The cap was chosen using the known failures. These scales are heuristics, not calibrated confidence intervals.

Blend the two height estimates using normalized inverse variance. Compute the variance of a two-component mixture around that mean, including the between-component term. Multiply the original vertical information by the ratio of ICP variance to mixture variance, capped at one. Scale both Z row and column by the square root of that gain. Feed this positive definite matrix and the blended measurement into the existing prefix GTSAM solver. No change to the control path.

Compare the horizontal baseline, the old vertical rule, the fixed two-vote check, the fixed current check, the adaptive gate alone, the gate with a blended height alone, the gate with information scaling alone and the full method. Use all nine [original profiles](../results/slam/height/) on all flights. Only the full method determines the verdict.

## Criteria

Use the emitted prism position RMSE with rigid alignment and the previous scoring mask. The upward ramp ends at +50 cm. Report the downward ramp separately. Measure response from the first keyframe to the first additional vertical insertion on the upward ramp, assigning full duration to a miss. This measures delay during replay, not CPU latency.

* On the four known flights, prevent the six original insertions (NYA queries 219 and 221, SBS 02 queries 196, 286, 290 and 292). Require a strict upward RMSE improvement over the fixed two-vote policy on at least three of four and lower mean response time over the four.
* On **every** flight, require recorded RMSE no more than 1 cm above the horizontal baseline, a real additional upward insertion and upward RMSE below the horizontal baseline. Respect the original 5 cm and 0.25° per-keyframe step limits on every profile.
* Separately on sbs_01, require upward RMSE within 1 cm of the fixed two-vote rule and a first upward insertion no later than that rule. No insertion gives insufficient evidence and cannot pass.

Require all criteria before calling the experiment a pass. The perturbations are synthetic graph inputs. The reference is for evaluation only. No live control deployment follows from an offline pass.
