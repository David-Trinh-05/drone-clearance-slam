"""Swept X500 envelope and empirical clearance correction."""
from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp


# base_link collision box, the two skids and struts, and four spinning rotors.
# Each radius encloses the corresponding SDF shape about its own center.
X500_CENTERS = np.array([
    [0, 0, 0.007],
    [0, -0.098, -0.123], [0, 0.098, -0.123],
    [0, -0.132, -0.2195], [0, 0.132, -0.2195],
    [0.174, -0.174, 0.06], [-0.174, 0.174, 0.06],
    [0.174, 0.174, 0.06], [-0.174, -0.174, 0.06],
])
X500_RADII = np.array([0.252, 0.106, 0.106, 0.126, 0.126, 0.148, 0.148, 0.148, 0.148])
LEVER = np.linalg.norm(X500_CENTERS, axis=1).max()
BODY_SPHERE_RADIUS = 0.40
MISSION_CLEARANCE = 0.04
SUPPORT_RADIUS = 0.30
SPARSE_BELOW = 9
STALE_ABOVE = 0.45


def box_distance(points, centers, half_extents):
    delta = np.abs(points - centers) - half_extents
    return np.linalg.norm(np.maximum(delta, 0), axis=-1) + np.minimum(np.max(delta, axis=-1), 0)


class Boxes:
    """Independent geometric reference for ground-truth scoring."""

    def __init__(self, centers, half_extents):
        self.centers = np.asarray(centers)
        self.half_extents = np.asarray(half_extents)

    def query(self, points):
        distances = box_distance(points[:, None, :], self.centers, self.half_extents)
        return distances.min(axis=1)

    def features(self, point):
        return None, None


class VoxelSurface:
    """The union of occupied voxel boxes, indexed by their centers."""

    def __init__(self, centers, resolution, tree=None, hit_stamps=None, current_stamp=None):
        self.tree = cKDTree(centers) if tree is None else tree
        self.half = resolution / 2
        self.corner = math.sqrt(3) * self.half
        self.hit_stamps = hit_stamps
        self.current_stamp = current_stamp

    def query(self, points):
        if not self.tree.n:
            return np.full(len(points), np.inf)
        count = min(8, self.tree.n)
        distances, indices = self.tree.query(points, k=count)
        indices = indices.reshape(len(points), count)
        estimates = box_distance(points[:, None, :], self.tree.data[indices], self.half).min(axis=1)
        if count == self.tree.n:
            return estimates
        kth_distance = distances.reshape(len(points), count)[:, -1]
        # An additional box can win only if its center is within its box distance
        # plus the voxel's circumsphere radius. Apply a small numeric tolerance.
        counts = np.maximum(estimates, 0) + self.corner + 1e-12
        for row in np.flatnonzero(counts > kth_distance):
            nearby = self.tree.query_ball_point(points[row], counts[row])
            if nearby:
                estimates[row] = min(estimates[row], box_distance(
                    points[row], self.tree.data[nearby], self.half
                ).min())
        return estimates

    def features(self, point):
        if not self.tree.n:
            return 0, None
        _, index = self.tree.query(point)
        support = int(self.tree.query_ball_point(self.tree.data[index], SUPPORT_RADIUS, return_length=True))
        age = None
        if self.hit_stamps is not None:
            age = max(0.0, (self.current_stamp - int(self.hit_stamps[index])) * 1e-9)
        return support, age


@dataclass(frozen=True)
class Clearance:
    lower: float
    upper: float
    support: int | None
    age_s: float | None


def sweep(positions, quaternions, centers=X500_CENTERS, max_step=0.06):
    """Sample sphere centers and bound travel between samples during translation and SLERP."""
    positions = np.asarray(positions)
    centers = np.asarray(centers)
    rotations = Rotation.from_quat(quaternions)
    lever = np.linalg.norm(centers, axis=1).max()
    batches = []
    max_padding = 0.0
    for i in range(1, len(positions)):
        length = np.linalg.norm(positions[i] - positions[i-1])
        angle = (rotations[i-1].inv() * rotations[i]).magnitude()
        center_travel = length + lever * angle
        count = max(1, math.ceil(center_travel / max_step))
        fraction = np.linspace(0, 1, count + 1)
        attitude = Slerp([0, 1], rotations[i-1:i+1])(fraction).as_matrix()
        sphere_centers = np.linspace(positions[i-1], positions[i], count + 1)[:, None, :]
        batches.append(sphere_centers + np.einsum("sij,bj->sbi", attitude, centers))
        max_padding = max(max_padding, center_travel / (2 * count))
    return np.concatenate(batches), max_padding


def measure(surface, points, padding, radii=X500_RADII):
    flat = points.reshape(-1, 3)
    distances = surface.query(flat).reshape(points.shape[:2]) - radii
    limit = np.argmin(distances)
    upper = float(distances.flat[limit])
    support, age = surface.features(flat[limit])
    return Clearance(upper - padding, upper, support, age)


def context(support, age):
    return ("sparse" if support < SPARSE_BELOW else "dense",
            "stale" if age > STALE_ABOVE else "fresh")


def fit(rows, quantile=0.95, features=("density", "age"), min_group=30):
    """Calibrate an empirical one-sided quantile of clearance overestimation."""
    active = tuple(i for i, name in enumerate(("density", "age")) if name in features)
    groups = {}
    errors = []
    for support, age, estimate, reference in rows:
        key = "/".join(context(support, age)[i] for i in active)
        error = estimate - reference
        groups.setdefault(key, []).append(error)
        errors.append(error)
    if not errors:
        raise ValueError("Calibration needs finite paired clearance measurements")

    def margin(values):
        return max(0.0, float(np.quantile(values, quantile, method="higher")))

    return dict(quantile=quantile, features=list(features), pooled=margin(errors),
                bins={key: dict(count=len(values), margin=margin(values))
                      for key, values in groups.items() if len(values) >= min_group})


def correction(calibration, support, age):
    key = "/".join(value for name, value in zip(("density", "age"), context(support, age))
                   if name in calibration["features"])
    return calibration["bins"].get(key, {"margin": calibration["pooled"]})["margin"]
