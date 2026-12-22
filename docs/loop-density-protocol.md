# Do nearby loop constraints get too much influence?

Fix this design before comparing outcomes. The two NTU VIRAL flights have already appeared in the [deskew comparison](deskew.md). This is an offline sensitivity study on familiar data.

## Primary test

Use the 190 and 77 fixed-pair measurements after full point compensation (mode `both`). Keep every original endpoint, transform and odometry edge. Use the same motion-conditioned odometry yaw noise, independent switch priors, batch QR and rigidly aligned Leica prism metric as before. Never select or weight a loop using a reference position.

Define neighbours by timestamps. For two ordered pairs (i,j) and (k,l), require both |t_i − t_k| ≤ W and |t_j − t_l| ≤ W. Use W = 5 seconds. For each loop count its neighbours including itself, n. Scale that loop's diagonal information by 1/n, equivalently multiply every standard deviation by √n. This offline rule sees the complete recording.

Compare against all loops at original weight, unchanged odometry and a uniform weight equal to the mean of 1/n on that flight. The latter matches total nominal loop information before switches. Count a consistent benefit specific to local density only if the rule strictly lowers unperturbed position RMSE versus **both** all loops and uniform scaling on **each** flight. Report separately whether it beats odometry. Do not tune the rule to the result.

## Controls and diagnostics

* Thin in query time order, breaking ties by earlier anchor. Keep a loop only if no already kept pair is its neighbour. Compare to 32 uniformly drawn subsets without replacement of that exact size and 32 random permutations of the density weights. Use NumPy default_rng with seeds 0–31, restarted for each control. Report medians and ranges. This samples policy variation, not independent flights.
* Repeat deterministic policies for W = 2 and 10 seconds. Run the same experiment on the 188 and 84 accepted pairs from the full corrected search. Also repeat all policies under the original graph-only drift injection. Keep the selection, weights and odometry noise bins fixed when injecting drift.
* Audit whether nearby constraints have similar signed distance errors on the original pairs with two Leica endpoints. Use estimated minus measured prism displacement magnitude. Compute global Moran's I with binary symmetric neighbours, excluding the diagonal. Compare with 999 shuffles of the signed errors (default_rng seed 2026 per flight). Report the reference range descriptively. This statistic cannot recover the full measurement covariance. Leave all unscorable constraints in graph runs.
* Record per-edge weights, switch estimates, per-condition RMSE and 95th percentile error. Check the scaling on identical repeated measurements in a Gaussian graph. Independent switch priors may break the Gaussian equivalence. No claim about flight control, fresh datasets or generalization from these two routes.
