# Registration from the query into the anchor's gravity-aligned frame.
uint32 anchor
uint32 query
float64[4] relative_pose  # x, y, z in m, yaw in rad
float64[16] information   # dimensionless symmetric W in row-major order
# Reserved-return summary. Zero support and sectors indicate no height estimate.
float64 height_m
float64 mad_m
float64 jackknife_m
uint32 support
uint32 runner_up
uint8 sectors
