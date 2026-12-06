"""Polar scan retrieval and robust, gravity-aligned point-to-plane ICP."""
from dataclasses import dataclass
from functools import cached_property

import numpy as np
from scipy.spatial import cKDTree

from slam.graph import rotate, wrap


def scan_points(points, resolution=0.18):
    points = np.asarray(points)
    points = points[np.isfinite(points).all(axis=1)]
    # Keep the floor in view at the inspection altitude. It constrains z
    # when walls and shelving primarily constrain the horizontal directions.
    keep = (np.linalg.norm(points[:, :2], axis=1) < 8) & (points[:, 2] > -2.4) & (points[:, 2] < 1.8)
    points = points[keep]
    _, indices = np.unique(np.floor(points / resolution).astype(int), axis=0, return_index=True)
    return points[indices]


@dataclass
class Scan:
    points: np.ndarray

    @cached_property
    def tree(self):
        return cKDTree(self.points)

    @cached_property
    def normals(self):
        _, indices = self.tree.query(self.points, k=9)
        cloud = self.points[indices]
        centered = cloud - cloud.mean(axis=1, keepdims=True)
        _, vectors = np.linalg.eigh(centered.transpose(0, 2, 1) @ centered)
        return vectors[:, :, 0]

    @cached_property
    def descriptor(self):
        # Azimuth and radial bins encode height spread and occupied support.
        x, y, z = self.points.T
        ring = np.minimum((np.hypot(x, y) * 2).astype(int), 15)
        azimuth = ((np.arctan2(y, x) + np.pi) * (36 / (2 * np.pi))).astype(int) % 36
        image = np.zeros((16, 36))
        np.maximum.at(image, (ring, azimuth), 2.45 + z)
        return image


def descriptor_match(reference, query, yaw):
    """Find the best sector shift close to the odometry yaw prior."""
    sector = 2 * np.pi / 36
    offset = int(round(yaw / sector))
    original = reference.descriptor
    query_image = query.descriptor
    norm = np.linalg.norm(original) * np.linalg.norm(query_image)
    if not norm:
        return 0.0, yaw
    matches = [(float(np.sum(original * np.roll(query_image, shift, axis=1)) / norm), shift)
               for shift in range(offset - 2, offset + 3)]
    score, shift = max(matches)
    return score, wrap(shift * sector)


@dataclass(frozen=True)
class Registration:
    pose: np.ndarray
    overlap: float
    rmse: float
    information_ratio: float
    reason: str


def register(reference, query, initial):
    """Map query points to the reference frame, seeded by relative odometry."""
    pose = initial.copy()
    information = 0.0
    if min(len(reference.points), len(query.points)) < 100:
        return Registration(pose, 0, np.inf, information, "few_points")
    for iteration in range(18):
        aligned = rotate(query.points, pose[3]) + pose[:3]
        distances, indices = reference.tree.query(aligned)
        correspond = distances < (0.48 if iteration < 5 else 0.28)
        if np.count_nonzero(correspond) < 80:
            return Registration(pose, 0, np.inf, information, "few_correspondences")
        points = aligned[correspond]
        normal = reference.normals[indices[correspond]]
        error = np.sum(normal * (points - reference.points[indices[correspond]]), axis=1)
        lever = points - pose[:3]
        yaw_column = -normal[:, 0] * lever[:, 1] + normal[:, 1] * lever[:, 0]
        jacobian = np.column_stack((normal, yaw_column))
        weights = np.sqrt(np.minimum(1.0, 0.05 / np.maximum(np.abs(error), 1e-8)))
        weighted = jacobian * weights[:, None]
        step, _, _, _ = np.linalg.lstsq(weighted, -error * weights, rcond=None)
        # Compare near the two-metre yaw lever arm rather than mixing
        # radians and metres directly in the observability test.
        scaled = weighted * [1.0, 1.0, 1.0, 0.5]
        info_eigen = np.linalg.eigvalsh(scaled.T @ scaled)
        information = float(info_eigen[0] / max(info_eigen[-1], 1e-12))
        pose += step
        pose[3] = wrap(pose[3])
        if np.linalg.norm(step) < 0.001:
            break

    aligned = rotate(query.points, pose[3]) + pose[:3]
    forward = reference.tree.query(aligned)[0]
    reverse = cKDTree(aligned).query(reference.points)[0]
    scores = (forward < 0.20, reverse < 0.20)
    overlap = float(min(np.mean(flag) for flag in scores))
    residual = np.r_[forward[scores[0]], reverse[scores[1]]]
    rmse = float(np.sqrt(np.mean(residual ** 2))) if len(residual) else np.inf
    if information < 0.002:
        reason = "degenerate_geometry"
    elif overlap < 0.55:
        reason = "overlap"
    elif rmse > 0.13:
        reason = "registration_error"
    elif np.linalg.norm(pose[:3] - initial[:3]) > 0.65 or abs(wrap(pose[3] - initial[3])) > 0.28:
        reason = "innovation"
    else:
        reason = "verified"
    return Registration(pose, overlap, rmse, information, reason)
