"""Compensate time-tagged returns to the end of a sweep using estimated body poses."""

from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from odometry.evaluate import MAX_GAP_S
from slam.cross_data import interpolate

ARCHIVE = Path("results/slam/deskew")
VARIANTS = ("raw", "translation", "rotation", "both", "resampled")


def representatives(points):
    return np.unique(np.floor(points / 0.6), axis=0, return_index=True)[1]


class Motion:
    def __init__(self, estimate):
        if (
            estimate.ndim != 2
            or estimate.shape[1] != 8
            or len(estimate) < 2
            or not np.isfinite(estimate).all()
            or not np.all(np.diff(estimate[:, 0]) > 0)
        ):
            raise ValueError("expected increasing time, xyz and xyzw")
        self.epoch = estimate[0, 0]
        self.samples = estimate.astype(float, copy=True)
        self.samples[:, 0] -= self.epoch
        self.times = self.samples[:, 0]
        self.rot = Slerp(self.times, Rotation.from_quat(self.samples[:, 4:]))

    def covered(self, start, stop):
        lo = np.searchsorted(self.times, start, side="right") - 1
        hi = np.searchsorted(self.times, stop)
        return lo >= 0 and hi < len(self.times) and np.all(np.diff(self.times[lo : hi + 1]) <= MAX_GAP_S)

    def compensate(self, body, offset_ns, duration_ns, stamp, *, reserve=False, full_cloud=False):
        """Point coordinates already include the sensor-to-body translation."""
        if (
            body.ndim != 2
            or body.shape[1] != 3
            or not len(body)
            or offset_ns.shape != (len(body),)
            or not np.isfinite(body).all()
            or not np.isfinite(offset_ns).all()
            or not np.isfinite(stamp)
            or not np.isfinite(duration_ns)
            or duration_ns <= 0
            or offset_ns.min() < 0
            or offset_ns.max() > duration_ns
        ):
            raise ValueError("invalid point times or coordinates")
        stop = stamp - self.epoch
        duration = duration_ns * 1e-9
        start = stop - duration
        raw = representatives(body)
        ok = self.covered(start, stop)
        stats = {
            "covered": int(ok),
            "duration_s": duration,
            "speed_mps": "",
            "turn_dps": "",
            "p95_shift_m": "",
        }
        if ok:
            # Signed subtraction avoids wrapping unsigned Ouster offsets.
            ticks, inv = np.unique(offset_ns, return_inverse=True)
            times = stop + (ticks.astype(float) - duration_ns) * 1e-9
            t = np.r_[times, start, stop]
            positions, rotations = interpolate(self.samples, t), self.rot(t)
            relative = rotations[-1].inv() * rotations
            shift = rotations[-1].inv().apply(positions - positions[-1])
            rotated = relative[inv].apply(body)
            translated = body + shift[inv]
            both = rotated + shift[inv]
            stats.update(
                speed_mps=np.linalg.norm(shift[-2]) / duration,
                turn_dps=np.degrees(relative[-2].magnitude()) / duration,
                p95_shift_m=np.percentile(np.linalg.norm(both - body, axis=1), 95),
            )
        else:
            rotated = translated = both = body
        if full_cloud:
            return both, stats
        new = representatives(both)
        clouds = {
            "raw": body[raw],
            "translation": translated[raw],
            "rotation": rotated[raw],
            "both": both[raw],
            "resampled": both[new],
        }
        if reserve:
            # Keep only raw return indices omitted by the final voxel selection.
            clouds["reserve"] = np.delete(both, new, axis=0)
        return {k: v.astype(np.float32) for k, v in clouds.items()}, stats


def prepare(name, folder, track, *, reserve=False):
    estimate = np.loadtxt(f"results/odometry/{name}.csv", delimiter=",", skiprows=1)
    motion = Motion(estimate)
    clouds = {v: {"stamps": track["stamps"], "poses": track["poses"]} for v in VARIANTS}
    if reserve:
        clouds["reserve"] = {}
    details = []
    with np.load(folder / f"{name}.npz") as f:
        data = dict(f)
    if not np.array_equal(data["stamps"], track["stamps"]):
        raise ValueError("unexpected keyframes")
    for k, stamp in enumerate(data["stamps"]):
        span = slice(*data["start"][k : k + 2])
        body = data["xyz"][span].astype(float) + data["lever"]
        variants, stats = motion.compensate(
            body, data["offset_ns"][span], data["duration_ns"][k], stamp, reserve=reserve
        )
        for variant, xyz in variants.items():
            clouds[variant][f"scan{k}"] = xyz
        details.append(
            {
                "k": k,
                "scan": data["scan"][k],
                "returns": len(body),
                "raw": len(variants["raw"]),
                "resampled": len(variants["resampled"]),
                **stats,
            }
        )
    return clouds, details
