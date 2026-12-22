"""Extract time-tagged returns at the original transfer-study keyframes."""

import argparse
from pathlib import Path

import numpy as np

from slam.cross_data import ARCHIVE as CROSS
from slam.cross_data import FLIGHTS


def capture(name, bag, output, tracks=CROSS):
    from rosbags.highlevel import AnyReader

    from slam.replay import LIDAR, LIDAR_TO_BODY, scan_array

    with np.load(tracks / f"{name}.npz") as track:
        expected = track["stamps"]
    times, durations, numbers, xyz, offsets = [], [], [], [], []
    with AnyReader([bag]) as reader:
        channels = [c for c in reader.connections if c.topic == LIDAR]
        if not channels:
            raise ValueError(LIDAR)
        for k, (channel, _, payload) in enumerate(reader.messages(connections=channels)):
            if k % 10:
                continue
            msg = reader.deserialize(payload, channel.msgtype)
            points = scan_array(msg).ravel()
            t = msg.header.stamp
            duration = int(points["t"].max())
            end = t.sec + t.nanosec * 1e-9 + duration * 1e-9
            if len(times) == len(expected) or end != expected[len(times)]:
                continue
            cloud = np.column_stack([points[a] for a in "xyz"])
            r = np.linalg.norm(cloud.astype(float), axis=1)
            keep = (r >= 2) & (r < 80)
            times.append(end)
            durations.append(duration)
            numbers.append(k)
            xyz.append(cloud[keep])
            offsets.append(points["t"][keep])
    if not np.array_equal(expected, times):
        raise ValueError(f"{name} failed to match keyframes, got {len(times)} of {len(expected)}")
    output.mkdir(exist_ok=True, parents=True)
    np.savez_compressed(
        output / f"{name}.npz",
        stamps=times,
        duration_ns=durations,
        scan=numbers,
        start=np.cumsum([0] + [len(x) for x in xyz]),
        xyz=np.concatenate(xyz),
        offset_ns=np.concatenate(offsets),
        lever=LIDAR_TO_BODY,
    )
    print(name, len(times), sum(map(len, xyz)), np.percentile(durations, [0, 50, 100]), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name", choices=FLIGHTS)
    parser.add_argument("bag", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    capture(args.name, args.bag, args.output)
