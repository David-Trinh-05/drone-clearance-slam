# From a LiDAR occupancy grid to a timed reference

Can the planner generate a jerk-limited reference for a new destination on an existing warehouse map? I replayed two **final occupancy snapshots from simulated FAST-LIO2 missions** and passed the resulting segment lengths to [ArcTempo's Rust S-curve solver](https://github.com/David-Trinh-05/arctempo/blob/79439feb483c58738a10ac8a8ecd27c424f472dc/src/scurve.rs). The live PX4 controller remains unchanged.

![A blocked direct crossing, the two-leg A* detour and the stop at the turn](../media/retiming.png)

Dark cells are occupied, white cells are observed free and grey cells are unknown in one horizontal slice. The search and body check use the 3D grid. The diagonal query skips the first goal of the wide route. Its direct line crosses a shelf. A* found a route through the central aisle, and shortcutting retained one turn at (7.5, 0, 1.5) m.

| Query | Length | S-curve | Quintic | Lower clearance bound on map |
|---|---:|---:|---:|---:|
| Wide route, six logged goal changes including the initial goal | 35.21 m | 99.46 s | 173.74 s | 0.927 m |
| New diagonal crossing on the wide map | 12.02 m | 33.90 s | 59.31 s | 0.165 m |
| Short development map | Incomplete | Withheld | Withheld | Unavailable |

These are planned reference times. The final map includes observations acquired later in the original flight. The results do not measure online replanning, actual flight time, controller tracking or clearance against ground truth.

## What gets checked

1. Rebuild the Euclidean distance field from the published 15 cm voxel evidence. Use the first logged start and consecutive distinct planner goals in the local odometry frame. Keep the original 1.2–2.0 m search band, with a 30,000 expansion budget for each offline query.
2. Require a complete path to every goal. Shortcut each leg using the planner's 0.44 m radius test. Recheck the nine-sphere X500 envelope at level attitude and 90° yaw, subtracting the interpolation allowance from clearance to occupied voxel boxes. Require at least 0.04 m. The occupancy check samples free center cells. Unobserved obstacles and attitude changes remain sources of uncertainty.
3. Stop at every retained corner to keep each motion on its checked segment. Use the existing 0.38 m/s speed bound. I chose 0.6 m/s² and 1.2 m/s³ for this experiment. These are design parameters without flight calibration.
4. Independently integrate the returned constant-jerk phases. Check jerk, acceleration endpoints, velocity at endpoints and every interior zero of acceleration, nonnegative speed, distance, time and terminal rest. Each segment can be reconstructed from its start point, unit direction and scalar phases.
5. Compare with a single quintic blend per identical stop-to-stop segment under the same limits. For length L and duration T, its peak speed, acceleration and jerk are 1.875 L/T, (10/√3) L/T² and 60 L/T³. The S-curve can sustain cruise speed over long legs. This comparison only covers the specified quintic baseline.

[Route generation and audit](../planning/retime.py) · [Regression tests](../planning/test_retime.py) · [Input hashes, points and jerk phases](../results/planning/retiming.json)

## Reproduction

With NumPy and SciPy installed, rebuild the routes and audit the published phases without a Rust build.

~~~sh
python -m unittest planning.test_retime
python -m planning.retime --verify
~~~

To regenerate the timings with Rust 1.85 or newer, run the following from the Drone Clearance SLAM root. The separate ArcTempo checkout lives under the ignored output directory.

~~~sh
git clone https://github.com/David-Trinh-05/arctempo.git results_local/arctempo
git -C results_local/arctempo checkout --detach 79439feb483c58738a10ac8a8ecd27c424f472dc
cargo build --manifest-path results_local/arctempo/Cargo.toml --release --locked --features cli --bin scurve
python -m planning.retime --scurve results_local/arctempo/target/release/scurve
diff results/planning/retiming.json results_local/retiming.json
~~~

The optional figure command uses Matplotlib and the published results.

~~~sh
python -m planning.plot_retime
~~~
