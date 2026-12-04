# Drone Clearance SLAM

An indoor inspection drone has two ways to reach the same shelf. This project studies how uncertainty in LiDAR–inertial localization and mapping should change the clearance required to fly through the narrower aisle.

**Implemented:** a Gazebo warehouse, a body-clearance scorer and two accepted PX4 SITL reference flights using simulated pose feedback. The planned sensor-driven stack, experiments and 12-week milestones are documented in the [research and engineering pipeline](docs/pipeline.md).

## Weeks 1–2 · Warehouse reference flight

A quadrotor travels to an inspection waypoint and returns. Two routes share the same start, goal and altitude. The scorer and Gazebo world generator share the same rack and wall dimensions. All coordinates use Gazebo ENU in metres.

### Run the geometry benchmark

From the repository root, with Node.js 18 or later:

```sh
node sim/test.cjs
node sim/cli.cjs reference short
node sim/cli.cjs reference wide
```

The racks leave a 1.20 m opening. A spherical 0.40 m envelope centered on the X500 base_link leaves 0.20 m on either side when centered. A 0.20 m lateral shift reaches contact. The wide route passes between the north rack and north wall. At 1.50 m altitude, the floor limits its nominal clearance to 1.10 m. Round-trip lengths are 20.0 m and 35.2 m. For the tested X500 model, base_link sits 0.24 m above the model origin. The runner rotates this offset into world ENU using the model attitude. The maximum swept rotor-mesh vertex radius about base_link is 0.3961 m rounded up, including rotor placement, STL scale and visual offset. The score measures separation of the enclosing sphere.

The scorer returns a signed clearance interval for a piecewise-linear trajectory. Positive values indicate separation. At the default 2 cm sampling step, the interval width is 1 cm. For recorded flights this bound applies to linear interpolation of logged positions. Missing Gazebo samples or motion between samples can introduce additional error.

### Run a simulator trial

Integration target: Linux, Gazebo Harmonic with Python bindings for gz-transport13 and gz-msgs10, a Gazebo-capable PX4 SITL source checkout with its model submodule initialized, Python 3 with `mavsdk==3.17.4`, and Node.js. Generate the world from the checkout's own default world to retain its PX4 sensor systems, physics, gravity and ground plane. Use standard real-time simulation speed.

```sh
# Terminal 1, repository root. Set PX4_DIR to your PX4-Autopilot source checkout.
mkdir -p build/worlds
node sim/cli.cjs world "$PX4_DIR/Tools/simulation/gz/worlds/default.sdf" > build/worlds/warehouse.sdf
export GZ_SIM_RESOURCE_PATH="$PX4_DIR/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH:-}"
gz sim -s -r build/worlds/warehouse.sdf
```

```sh
# Terminal 2. Use a fresh working directory for each trial.
build="$PX4_DIR/build/px4_sitl_default"
cd "$(mktemp -d)"
PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 PX4_GZ_WORLD=warehouse "$build/bin/px4" -d "$build/etc"
```

```sh
# Terminal 3, repository root, with Gazebo bindings and mavsdk importable.
python3 sim/fly.py short short-truth.json
node sim/accept.cjs short short-truth.json
```

Restart SITL at the same spawn and repeat with `wide wide-truth.json`. The runner uses the Gazebo vehicle model pose as feedback and sends PX4 bounded NED velocity setpoints. Takeoff and landing are excluded from the inspection trace. If the process exits with an error, retain the trace for debugging and mark the trial incomplete. Choose a new output filename on retry. If the spawned model is named differently, pass its exact name via `--model`.

### Acceptance

Both closed-loop reference flights completed and landed on 2026-12-04. One accepted trial per route is included.

| Route | Reference length | Flown length | Reference clearance | Minimum clearance interval | Nearest obstacle |
|---|---:|---:|---:|---:|---|
| Short | 20.00 m | 20.21 m | 0.20 m | 0.114–0.124 m | South rack |
| Wide | 35.20 m | 36.68 m | 1.10 m | 0.695–0.705 m | North rack |

The short flight came 7.6 cm south of the aisle center at its closest point. On the wide flight the body center reached y = 3.305 m alongside the north rack versus a planned 3.800 m. This lateral tracking error made the rack the limiting obstacle. An earlier short trial rose above shelf height. The final controller regulates vertical speed independently of horizontal waypoint distance and settles at inspection altitude before recording.

1. Geometry tests pass, including centered, offset, tangent, penetrating and between-waypoint cases.
2. Both PX4 trials complete the outbound and return legs and land. Save each truth trace and its clearance report alongside the exact PX4 revision and simulator version.
3. Compare the scored trajectories with their reference intervals. Investigate the closest obstacle and location for any lost clearance. A flight's measured minimum depends on tracking error.

The acceptance checker verifies start and return within 8 cm, waypoint order, positive lower clearance bound, and passage through the intended aisle with the whole proxy below rack height. The JSON reports also include takeoff and landing transitions from the PX4 ULog. Score either archived inspection trace with:

```sh
node sim/accept.cjs short results/warehouse/short-truth.json
node sim/accept.cjs wide results/warehouse/wide-truth.json
```

Tests used Ubuntu 24.04.4, Gazebo Sim 8.11.0, Python 3.12.3, MAVSDK 3.17.4 and Node 20.20.2. The existing PX4 SITL build came from a locally modified checkout at `85df8c2281c2466b30a121b22b0bf33dc69bcfe4` (executable SHA-256 `a5fff9ba081b70bd7f9fab01907497eb016eb47178d23239ac900a51dca0150c`). Gazebo model revision: `d754381a1cecdd7f17050acd72bf5bf1327bced6`.

[PX4 Gazebo simulation and custom worlds](https://docs.px4.io/main/en/sim_gazebo_gz/index)
