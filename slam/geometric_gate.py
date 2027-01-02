"""Offline verification of a proposed xyz+yaw measurement on neighbouring scans."""

from dataclasses import dataclass
from functools import cached_property, lru_cache

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from slam.graph import rotate, wrap


@dataclass(frozen=True)
class Decision:
    reason: str
    overlap: float = 0.0
    support: int = 0
    ratio: float = 0.0
    correction_m: float = 0.0
    correction_deg: float = 0.0

    @property
    def accepted(self):
        return self.reason == "verified"


@dataclass
class Surface:
    points: np.ndarray

    @cached_property
    def tree(self):
        return cKDTree(self.points)

    @cached_property
    def planes(self):
        _, indices = self.tree.query(self.points, k=10)
        local = self.points[indices]
        centered = local - local.mean(axis=1, keepdims=True)
        values, axes = np.linalg.eigh(centered.transpose(0, 2, 1) @ centered / 10)
        valid = (values[:, 1] > 0.02) & (values[:, 0] < 0.15 * values[:, 1])
        return axes[:, :, 0], valid


def overlap(left, right, pose):
    """Weaker of the two directed point coverages at the supplied transform."""
    forward = rotate(right.points, pose[3]) + pose[:3]
    reverse = rotate(left.points - pose[:3], -pose[3])
    return float(
        min(
            np.mean(left.tree.query(forward, distance_upper_bound=0.9)[0] < 0.9),
            np.mean(right.tree.query(reverse, distance_upper_bound=0.9)[0] < 0.9),
        )
    )


def verify(left, right, proposed):
    """Probe the local geometric fit. Never replace a measurement with the probe."""
    pose = np.array(proposed, dtype=float, copy=True)
    if pose.shape != (4,) or not np.isfinite(pose).all():
        raise ValueError("expected a finite xyz+yaw pose")
    if min(len(left.points), len(right.points)) < 100:
        return Decision("sparse")
    coverage = overlap(left, right, pose)
    if coverage < 0.40:
        return Decision("overlap", coverage)
    normals, planar = left.planes
    for iteration in range(12):
        lever = rotate(right.points, pose[3])
        aligned = lever + pose[:3]
        dist, idx = left.tree.query(aligned, distance_upper_bound=1.5)
        keep = np.flatnonzero(dist < (1.5 if iteration < 4 else 0.9))
        keep = keep[planar[idx[keep]]]
        if len(keep) < 80:
            return Decision("support", coverage, len(keep))
        n = normals[idx[keep]]
        residual = np.sum(n * (aligned[keep] - left.points[idx[keep]]), axis=1)
        # Scale the yaw column at a 10 m lever arm before testing observability.
        spin = n[:, 1] * lever[keep, 0] - n[:, 0] * lever[keep, 1]
        w = np.sqrt(np.minimum(1.0, 0.10 / np.maximum(abs(residual), 1e-12)))
        jac = w[:, None] * np.column_stack((n, spin / 10.0))
        eig = np.linalg.eigvalsh(jac.T @ jac)
        ratio = float(eig[0] / max(eig[-1], 1e-12))
        if ratio < 0.002:
            return Decision("degenerate", coverage, len(keep), ratio)
        step = np.linalg.lstsq(jac, -w * residual, rcond=None)[0]
        pose += step * [1.0, 1.0, 1.0, 0.1]
        if np.linalg.norm(step) < 0.002:
            break
    distance = float(np.linalg.norm(pose[:3] - proposed[:3]))
    angle = float(np.rad2deg(abs(wrap(pose[3] - proposed[3]))))
    if distance > 0.30:
        reason = "translation"
    elif angle > 2.0:
        reason = "rotation"
    elif np.linalg.norm(step) >= 0.02:
        reason = "unstable"
    else:
        reason = "verified"
    return Decision(reason, coverage, len(keep), ratio, distance, angle)


class AdjacentScans:
    """Create a pair of local maps excluding the two scans used for registration."""

    def __init__(self, graph, cache):
        self.raw = np.asarray(graph["odom"])
        self.tilt = Rotation.from_quat(graph["tilt"])
        self.cache = cache
        self.center = lru_cache(maxsize=32)(self._center)
        self.neighbours = lru_cache(maxsize=24)(self._neighbours)
        if not np.array_equal(graph["stamps"], cache["stamps"]):
            raise ValueError("cache and graph have different timestamps")
        rotations = Rotation.from_euler("z", self.raw[:, 3]) * self.tilt
        np.testing.assert_allclose(cache["poses"][:, :3, 3], self.raw[:, :3], atol=1e-8, rtol=0)
        np.testing.assert_allclose(cache["poses"][:, :3, :3], rotations.as_matrix(), atol=1e-8, rtol=0)

    def _center(self, i):
        points = self.cache[f"scan{i}"].astype(float)
        if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
            raise ValueError("invalid scan")
        return Surface(self.tilt[i].apply(points))

    def _neighbours(self, i, past=False):
        if i < (2 if past else 1) or i + (0 if past else 1) >= len(self.raw):
            return Surface(np.empty((0, 3)))
        clouds = []
        for k in (i - 2, i - 1) if past else (i - 1, i + 1):
            offset = rotate(self.raw[k, :3] - self.raw[i, :3], -self.raw[i, 3])
            points = rotate(self.center(k).points, self.raw[k, 3] - self.raw[i, 3]) + offset
            clouds.append(points[np.linalg.norm(points, axis=1) < 35.0])
        combined = np.vstack(clouds)
        _, ids = np.unique(np.floor(combined / 0.55).astype(int), axis=0, return_index=True)
        return Surface(combined[ids])

    def check(self, i, j, pose, *, past=False):
        if not 0 <= i < j < len(self.raw):
            raise ValueError("invalid endpoints")
        if j - i < 3 or i == 0 or (not past and j + 1 >= len(self.raw)):
            return Decision("missing_context")
        return verify(self.neighbours(i), self.neighbours(j, past), pose)

    def filter_edges(self, edges):
        """Select graph inputs before solving. Preserve every odometry factor."""
        decisions = {k: self.check(e.start, e.end, e.transform) for k, e in enumerate(edges) if e.loop}
        return [e for k, e in enumerate(edges) if not e.loop or decisions[k].accepted], decisions
