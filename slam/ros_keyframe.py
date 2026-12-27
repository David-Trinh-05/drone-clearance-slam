"""Serialize a single gravity-aligned keyframe for the ROS graph."""

from clearance_slam.srv import PushKeyframe


def request(k, stamp, pose, sigma, candidate):
    req = PushKeyframe.Request(index=k, yaw_sigma_rad=float(sigma))
    req.header.frame_id = "clearance_odom"
    sec = int(stamp)
    nanos = round(float(stamp - sec) * 1e9)
    req.header.stamp.sec = sec + nanos // 10**9
    req.header.stamp.nanosec = nanos % 10**9
    req.odom_pose = pose.tolist()
    if candidate is not None:
        loop, weight, vote = candidate
        req.has_candidate = True
        c = req.candidate
        c.anchor, c.query = int(loop["start"]), int(loop["end"])
        c.relative_pose = list(map(float, loop["transform"]))
        c.information = weight.flatten().tolist()
        c.height_m = float(vote.height or 0.0)
        c.mad_m, c.jackknife_m = float(vote.mad), float(vote.jackknife)
        c.support, c.runner_up, c.sectors = vote.support, vote.runner, vote.sectors
    return req
