# Global LiDAR place recognition protocol

## Split and scope

Calibrate the score cutoff on KITTI odometry 06 only. Use 00, 05 and 07 for regression because the [geometric](geometric-verification.md) and [temporal](temporal-verification.md) studies already exposed their failure cases. Reserve 08 and 09 for a fixed transfer test. Freeze the retrieval implementation, threshold and evaluation plan before ranking either new sequence. Each drive starts with an empty history. There is no training across drives.

Sample every tenth Velodyne frame starting at zero. Use the archived KISS-ICP sample points or the same range filter and voxel sampling with deskew disabled. Keep each scan in its sensor frame. Only timestamps and points may enter retrieval or registration. Do not use a spatial search radius, pose estimate, tilt correction, odometry yaw seed or future keyframe. At query j, search all earlier frames at least 20 seconds old. Skip queries with no eligible history. Include queries with no true revisit in false-positive counts.

## Ranking

Implement a Scan Context variant following [Kim and Kim's approach](https://github.com/gisbi-kim/scancontext_tro). Divide an 80 m radius into 20 rings and 60 sectors. Store the maximum sensor height plus 2 m in each cell, with a floor of zero. Ring means provide a yaw-invariant key. Rank by ascending Euclidean key distance and rerank the best 20 with mean cosine over mutually occupied sectors, maximizing over all 60 circular shifts. Break ties by earlier keyframe, then smallest shift for a given pair. A positive shift rotates the query into the historical frame. The FFT computes exact circular correlations up to floating-point rounding.

Compare the earlier radial-height histogram (same binning in the sensor frame), ring keys alone, full history with fixed yaw, the 20-candidate method and full history with yaw search. Report Recall@1/5/10 over queries having at least one eligible reference within 8 m in 3D. A correct top hit can be any such reference. Also report shortlist coverage, yaw errors on correct top hits and the rank of 07 pair 66–92 and 00 pairs 12–56 and 58–156. Missing from the shortlist does not imply the pair would fail verification.

## Acceptance and registration

Use one global threshold on the shortlisted method's top score. Among distinct scores on 06 maximize correct accepted pairs at empirical precision ≥95% and at least five correct pairs. Prefer the higher cutoff on ties. Lock before transfer. Report accepted correct / accepted and accepted correct / revisit queries by route, with no-match queries included in the first denominator. No acceptance means undefined precision.

Try the original 6-DoF point-to-point ICP on every accepted top hit. Compare identity, predicted yaw, and predicted yaw with an XY seed. For the last variant search yaw offsets −6°, 0°, +6° and translations up to ±10 m per axis on a 0.5 m occupancy grid using points between −0.8 and 3.2 m in height. Use the strongest cross-correlation, preferring less rotation correction then shorter translation on ties. Keep the original 40% overlap requirement. Score final relative pose separately using 0.50 m translation and 3° wrapped yaw error. Do not insert these proposals into a live graph.

## Decision

Recommend further use of this operating point only if the shortlisted method improves pooled Recall@1 over the radial baseline on 08 and 09, does not reduce Recall@5 on either, and reaches at least 95% accepted place precision with at least one true acceptance on **each** new recording. Record any miss without retuning. A reference within 8 m does not certify a useful loop transform. Registration accuracy and single-thread query time are diagnostic. Repeated queries are correlated.
