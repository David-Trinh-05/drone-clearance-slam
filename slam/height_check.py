"""Height votes on return indices excluded from the ICP input."""

from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree

from slam.graph import rotate


def patches(points, neighbors=12):
    """Extract near-horizontal surface samples in a level frame."""
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError("expected finite xyz")
    if not isinstance(neighbors, (int, np.integer)) or neighbors < 3:
        raise ValueError("need at least three neighbors")
    if len(points) < neighbors:
        return points[:0]
    distance, index = cKDTree(points).query(points, k=neighbors)
    x = points[index].astype(float, copy=False)
    x -= x.mean(axis=1, keepdims=True)
    values, axes = np.linalg.eigh(x.transpose(0, 2, 1) @ x)
    keep = (
        (distance[:, -1] <= 1.5)
        & (values[:, 1] > 1e-5)
        & (values[:, 0] <= 0.12 * values[:, 1])
        & (abs(axes[:, 2, 0]) >= 0.9)
    )
    return points[keep]


@dataclass(frozen=True)
class Vote:
    height: float | None
    pairs: int
    support: int
    runner: int
    mad: float = 0.0
    jackknife: float = 0.0
    sectors: int = 0

    @property
    def reliable(self):
        return self.height is not None and self.support >= 30 and self.support >= 1.25 * self.runner

    def accepts(self, measured_z):
        return self.reliable and abs(self.height - measured_z) <= 0.08 + 1e-12


def estimate(anchor, query, xy, yaw, *, dispersion=False):
    """Inputs are two sets of level surface samples and odometry xy/yaw only."""
    if any(x.ndim != 2 or x.shape[1] != 3 or not np.isfinite(x).all() for x in (anchor, query)):
        raise ValueError("expected finite xyz patches")
    if np.shape(xy) != (2,) or not np.isfinite([*xy, yaw]).all():
        raise ValueError("invalid planar pose")
    if min(len(anchor), len(query)) == 0:
        return Vote(None, 0, 0, 0)
    moved = rotate(query, yaw)
    moved[:, :2] += xy
    dist, idx = cKDTree(anchor[:, :2]).query(moved[:, :2])
    reverse = cKDTree(moved[:, :2]).query(anchor[:, :2])[1]
    keep = (dist <= 0.30) & (reverse[idx] == np.arange(len(query)))
    dz = anchor[idx[keep], 2] - moved[keep, 2]
    if not len(dz):
        return Vote(None, 0, 0, 0)
    # Modes are chosen by support alone. The proposal's z never breaks ties.
    centers = np.unique(np.rint(dz / 0.025)) * 0.025
    ordered = np.sort(dz)
    count = np.searchsorted(ordered, centers + 0.075 + 1e-12, side="right") - np.searchsorted(
        ordered, centers - 0.075 - 1e-12
    )
    best = np.argmax(count)
    peak = centers[best]
    runner = count[abs(centers - peak) >= 0.20 - 1e-12].max(initial=0)
    members = abs(dz - peak) <= 0.075 + 1e-12
    heights = dz[members]
    height = float(np.median(heights))
    fields = height, len(dz), int(count[best]), int(runner)
    if not dispersion:
        return Vote(*fields)
    locations = anchor[idx[keep][members], :2]
    mad = float(np.median(abs(heights - height)))
    jackknife, sectors = sector_spread(heights, locations)
    return Vote(*fields, mad, jackknife, sectors)


def sector_spread(heights, xy):
    """Leave one occupied azimuth sector out at a time within the winning band."""
    angle = np.arctan2(xy[:, 1], xy[:, 0])
    labels = np.floor(angle * 4 / np.pi).astype(int) % 8
    occupied = np.unique(labels)
    n = len(occupied)
    if n < 2:
        return 0.0, n
    replicas = np.array([np.median(heights[labels != k]) for k in occupied])
    return float(np.sqrt((n - 1) / n * np.sum((replicas - replicas.mean()) ** 2))), n
