# Clearance SLAM for ROS 2 Jazzy

This package turns the [height verification experiment](../docs/adaptive.md) into a pair of ROS 2 nodes. The Python node finds places, aligns LiDAR scans and checks neighbouring observations. The C++17 node decides which constraints enter GTSAM, solves the current graph and emits a bounded correction. Either a scan client or an existing front end can drive the graph.

[Decision age and backlog](../results/ros2/latency/) · [Latency and memory](../results/ros2/performance/) · [Replay results](../results/ros2/) · [C++ core](clearance_slam/src/backend.cpp) · [Solver](clearance_slam/src/solve.cpp) · [Scan node](clearance_slam/scripts/scan_node.py) · [Tests](clearance_slam/test/)

~~~mermaid
flowchart LR
    Input["Body cloud + odometry at sweep end"] -->|PushScan| Front["Python · place search and ICP"]
    Front -->|PushKeyframe| Graph["C++ · admission and GTSAM"]
    Archive["Saved proposals and odometry"] -->|Alternative input| Graph
    Graph --> Pose["Pose in clearance_map"]
    Graph --> TF["clearance_map → clearance_odom"]
~~~

## Build and run the demo

Use Ubuntu 24.04, ROS 2 Jazzy and system Python 3.12. Start at the root of this checkout. Keep the full repository layout because the build shares the original GTSAM factor headers, Python algorithms and frozen calibrations. The installed nodes run outside the source tree.

~~~bash
source /opt/ros/jazzy/setup.bash
sudo apt-get install cmake g++ make python3-colcon-common-extensions python3-scipy \
  libboost-all-dev libtbb-dev libeigen3-dev ros-jazzy-gtsam ros-jazzy-nav-msgs \
  ros-jazzy-sensor-msgs-py ros-jazzy-tf2-ros ros-jazzy-std-srvs \
  ros-jazzy-launch-xml ros-jazzy-rosidl-default-generators
mkdir -p results_local/ros2
(cd results_local/ros2 && CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build \
  --base-paths ../../ros2 --cmake-args -DCMAKE_BUILD_TYPE=Release)
source results_local/ros2/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch clearance_slam graph.launch.xml
~~~

In another terminal from the same checkout, run the following against a fresh graph.

~~~bash
source /opt/ros/jazzy/setup.bash
source results_local/ros2/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run clearance_slam demo
~~~

The [demo](clearance_slam/scripts/demo.py) sends 71 synthetic keyframes. The first candidate at frame 62 lacks a peer. Frame 64 adds one vertical edge and the published height moves by 5 cm. At frame 68 it settles near 22.44 cm. To repeat the demo, call the graph reset service after the previous client stops.

~~~bash
ros2 service call /clearance_graph/reset std_srvs/srv/Trigger '{}'
ros2 interface show clearance_slam/srv/PushKeyframe
~~~

## Connect LiDAR keyframes

Stop the graph-only launch before starting the combined launch in the same namespace.

~~~bash
ros2 launch clearance_slam scans.launch.xml
~~~

Send one [PushScan](clearance_slam/srv/PushScan.srv) request at a time to **/clearance_scans/push**. The [scan replay client](../slam/ros_sweeps.py) shows the exact ROS message layout. Services keep the scan and pose in one transaction, provide backpressure and expose a decision for every index.

- Supply a packed single-row PointCloud2 with finite x, y and z in metres using a common floating-point type. The input has 100 to 100,000 points and at least 100 occupied 0.6 m voxels. Transform points to clearance_body, deskew to the sweep end and preserve returns for the height check. Supply Odometry for clearance_odom → clearance_body with a unit quaternion and exactly the same timestamp. Use one producer, contiguous indices starting at zero and strictly increasing stamps.
- The front end splits voxel representatives from reserved returns. It retrieves a Scan Context match at least 20 seconds old, runs grid-seeded ICP and checks neighbouring scans. When frame k arrives, query k − 2 has its full observation window. Any surviving proposal carries the estimated transform, curvature-derived weights and reserved height statistics. The frontend selects the yaw noise from the original KITTI calibration.
- The scan node ends each successful transaction by caching that keyframe. A malformed request returns a reason and can be corrected at the same index. If a graph response is lost, the scan node blocks further requests because the graph might already have committed. Restart both nodes for a fresh scan session. Avoid direct graph writes or resets during a scan session.

## Choose a verification window

Start both nodes with the same read-only **verification** parameter. The [comparison](../results/ros2/early/) explains the measured trade-offs.

~~~bash
ros2 launch clearance_slam scans.launch.xml verification:=adaptive workers:=4
~~~

| Mode | Release frame for query j | Required motion votes |
|---|---|---|
| fixed (default) | j + 2 | At least three of four |
| past | j | Both previous scans, with a past-only query map |
| strict | j + 1 | All three available scans |
| adaptive | j + 1 or j + 2 | Three votes, with a fourth check if needed |

The graph accepts one proposal per frame and requires strictly increasing query indices. With adaptive verification, an older deferred proposal has priority. If it occupies the slot, the newer query waits for its full window. The graph measures support expiry from the actual release stamp. No extra keyframes are synthesized at shutdown. Use the default mode to reproduce the original benchmarks and the graph demo.

## Use the graph alone

The [PushKeyframe](clearance_slam/srv/PushKeyframe.srv) service at **/clearance_graph/push** takes a stamped gravity-aligned xyz+yaw state in odometry coordinates, the incoming yaw standard deviation in radians and at most one [candidate](clearance_slam/msg/LoopCandidate.msg). Use metres, radians and row-major dimensionless 4×4 information. The relative transform maps the query into its anchor frame. A missing height vote uses zero counts and sectors.

| Reply | Meaning |
|---|---|
| success=false | Invalid request, capacity reached or solver error. No keyframe was committed. |
| NONE | Committed odometry without a proposal |
| REJECTED | Committed odometry and withheld the proposed edge |
| HORIZONTAL | Inserted the original measurement after horizontal consensus |
| VERTICAL | Inserted a blended Z measurement with adjusted information |

A peer index of −1 means no supporting query. The default solver rebuilds the current graph prefix on insertion with switchable factors and a QR solve. At each keyframe the output can move at most 5 cm and 0.25° relative to the propagated pose. These bounds apply to the correction step, excluding vehicle motion. Emitted poses stay immutable.

| Output | Type | Meaning |
|---|---|---|
| /clearance_graph/pose | geometry_msgs/PoseStamped | Position and yaw in clearance_map |
| /clearance_graph/correction | geometry_msgs/TransformStamped | Transform mapping odometry coordinates into clearance_map |
| /tf | tf2_msgs/TFMessage | The same transform when publish_tf is enabled |

The outputs preserve the keyframe timestamp. The [startup parameters](clearance_slam/config/graph.yaml) are read-only. The graph-only launch accepts a config file and namespace. The scan adapter requires the default frame names. Only enable TF when this node is the sole authority for the map-to-odom edge. The optional namespace changes ROS names and leaves TF frame names intact.

## Choose a solver and worker count

Both launch files accept a graph config. The default **batch** solver reproduces the reference replay. For **isam2**, start a fresh graph with the incremental preset. The combined launch also accepts one to four workers for the four neighbouring scan checks. The default is four. Set one to run those checks sequentially.

~~~bash
cfg="$(ros2 pkg prefix --share clearance_slam)/config/isam2.yaml"
ros2 launch clearance_slam scans.launch.xml config:="$cfg" workers:=4
~~~

For a graph-only demo use **graph.launch.xml** with the same config argument and omit workers. Use one solver for the whole session. The incremental mode updates a persistent Bayes tree on every keyframe, including frames without loops. Only an accepted loop changes the correction target. Reset drops both the graph history and the tree. A failed update discards the derived tree and the next request rebuilds it from the committed prefix. [Compare the trade-offs](../results/ros2/performance/).

## Run the checks

From a fresh terminal at the repository root, use the same command as CI.

~~~bash
source /opt/ros/jazzy/setup.bash
bash ros2/verify.sh
~~~

This builds with colcon, runs CTest, starts the installed nodes for the room and transport checks, then replays 45 graph scenarios with each solver. [Replaying real LiDAR](../results/ros2/) is a separate test that needs the original timed sweeps.

## Operating limits

This is a keyframe SLAM pipeline downstream of an odometry source. The package does not estimate motion from raw IMU packets, command PX4 or replace the local control path. Python retrieval stores each ring key and spectrum once, then searches the eligible prefix. Both solvers retain graph history. Memory grows with session length. Use one request in flight, allow for processing delays and stop at the configured capacity of 2,000 keyframes by default. The scan adapter also caps sessions at 2,000. The experiments establish replay behaviour. Onboard timing and flight safety require separate evaluation.
