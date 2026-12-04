# Drone Clearance SLAM

## Weeks 1–2 · Warehouse reference flight

A quadrotor travels to an inspection waypoint and returns. Two routes share the same start, goal and altitude. The scorer and Gazebo world generator share the same rack and wall dimensions. All coordinates use Gazebo ENU in metres.

### Run the geometry benchmark

From the repository root, with Node.js 18 or later:

```sh
node sim/test.cjs
node sim/cli.cjs reference short
node sim/cli.cjs reference wide
```

The racks leave a 1.20 m opening. A spherical 0.40 m envelope centered on the vehicle model origin leaves 0.20 m on either side when centered. A 0.20 m lateral shift reaches contact. The wide route passes between the north rack and north wall. At 1.50 m altitude, the floor limits its nominal clearance to 1.10 m. Round-trip lengths are 20.0 m and 35.2 m. The sphere is a proposed body proxy; verify rotor tips, vertical extent and model-origin alignment against the specific airframe before interpreting the score as physical clearance.

The scorer returns a signed clearance interval for a piecewise-linear trajectory. Positive values indicate separation. At the default 2 cm sampling step, the interval width is 1 cm. For recorded flights this bound applies to linear interpolation of logged positions. Missing Gazebo samples or motion between samples can introduce additional error.

### Run a simulator trial

Integration target: Linux, Gazebo Harmonic with Python bindings for gz-transport13 and gz-msgs10, a Gazebo-capable PX4 SITL source checkout with its model submodule initialized, Python 3 with MAVSDK-Python supporting udpin URLs, and Node.js. Generate the world from the checkout's own default world to retain its PX4 sensor systems, physics, gravity and ground plane. Use standard real-time simulation speed.

```sh
# Terminal 1, repository root. Set PX4_DIR to your PX4-Autopilot source checkout.
mkdir -p build/worlds
node sim/cli.cjs world "$PX4_DIR/Tools/simulation/gz/worlds/default.sdf" > build/worlds/warehouse.sdf
export GZ_SIM_RESOURCE_PATH="$PWD/build/worlds:${GZ_SIM_RESOURCE_PATH:-}"
cd "$PX4_DIR"
PX4_GZ_WORLD=warehouse make px4_sitl gz_x500
```

```sh
# Terminal 2, repository root, with Gazebo bindings and mavsdk importable.
python3 sim/fly.py short short-truth.json
node sim/cli.cjs score short-truth.json
```

Restart SITL at the same spawn and repeat with `wide wide-truth.json`. The runner uses the Gazebo vehicle model pose as feedback and sends PX4 bounded NED velocity setpoints. Takeoff and landing are excluded from the inspection trace. If the process exits with an error, retain the trace for debugging and mark the trial incomplete. Choose a new output filename on retry. If the spawned model is named differently, pass its exact name via `--model`.

### Acceptance

1. Geometry tests pass, including centered, offset, tangent, penetrating and between-waypoint cases.
2. Both PX4 trials complete the outbound and return legs and land. Save each truth trace and its clearance report alongside the exact PX4 revision and simulator version.
3. Compare the scored trajectories with their reference intervals. Investigate the closest obstacle and location for any lost clearance. A flight's measured minimum depends on tracking error.

The reference benchmark has been exercised. Closed-loop flight and envelope validation are pending.

[PX4 Gazebo simulation and custom worlds](https://docs.px4.io/main/en/sim_gazebo_gz/index)
