"""Publish the Gazebo 3D scan in FAST-LIO's Ouster PointCloud2 format."""
import numpy as np
import rclpy
from gz.msgs10.laserscan_pb2 import LaserScan
from gz.transport13 import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import PointCloud2, PointField

LAYOUT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"),
                   ("t", "<u4"), ("reflectivity", "<u2"), ("ring", "u1"),
                   ("ambient", "<u2"), ("range", "<u4")])
TYPES = {"f": PointField.FLOAT32, "u1": PointField.UINT8, "u2": PointField.UINT16, "u4": PointField.UINT32}


def cloud(scan):
    ranges = np.array(scan.ranges).reshape(scan.vertical_count, scan.count)
    pitch = scan.vertical_angle_min + scan.vertical_angle_step * np.arange(scan.vertical_count)[:, None]
    yaw = scan.angle_min + scan.angle_step * np.arange(scan.count)
    valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    ring, beam = np.nonzero(valid)
    distances = ranges[valid]
    points = np.zeros(len(ring), dtype=LAYOUT)
    horizontal = distances * np.cos(pitch[ring, 0])
    points["x"], points["y"] = horizontal * np.cos(yaw[beam]), horizontal * np.sin(yaw[beam])
    points["z"], points["ring"] = distances * np.sin(pitch[ring, 0]), ring
    points["range"] = distances * 1000
    # Gazebo captures all rays at one instant. Encode them at the end of the scan window.
    period_ns = 100_000_000
    points["t"] = period_ns
    stamp = scan.header.stamp
    start_ns = stamp.sec * 10**9 + stamp.nsec - period_ns
    msg = PointCloud2()
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(start_ns, 10**9)
    msg.header.frame_id = "warehouse_lidar"
    msg.height, msg.width = 1, len(points)
    for name in LAYOUT.names:
        dtype, offset = LAYOUT.fields[name]
        datatype = TYPES["f" if dtype.kind == "f" else f"u{dtype.itemsize}"]
        msg.fields.append(PointField(name=name, offset=offset, datatype=datatype, count=1))
    msg.point_step, msg.row_step = LAYOUT.itemsize, points.nbytes
    msg.is_dense, msg.data = True, points.tobytes()
    return msg


if __name__ == "__main__":
    rclpy.init()
    node = rclpy.create_node("warehouse_scan_bridge")
    publisher = node.create_publisher(PointCloud2, "/warehouse/points", 10)
    transport = Node()
    def publish(scan):
        if rclpy.ok():
            publisher.publish(cloud(scan))
    topic = "/warehouse/lidar"
    if not transport.subscribe(LaserScan, topic, publish):
        raise RuntimeError("Could not subscribe to Gazebo lidar")
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        transport.unsubscribe(topic)
        node.destroy_node()
        rclpy.try_shutdown()
