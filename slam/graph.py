"""Gravity-aligned pose graph with xyz translation and wrapped yaw in radians."""
from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def rotate(points, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    x, y, z = np.moveaxis(np.asarray(points), -1, 0)
    return np.stack((c*x - s*y, s*x + c*y, z), axis=-1)


def compose(parent, child):
    return np.r_[parent[:3] + rotate(child[:3], parent[3]), wrap(parent[3] + child[3])]


def relative(parent, child):
    return np.r_[rotate(child[:3] - parent[:3], -parent[3]), wrap(child[3] - parent[3])]


def correction(raw, optimized):
    """Return the transform that maps the supplied odometry pose into the map."""
    yaw = wrap(optimized[3] - raw[3])
    return np.r_[optimized[:3] - rotate(raw[:3], yaw), yaw]


@dataclass(frozen=True)
class Edge:
    start: int
    end: int
    transform: np.ndarray
    sigma: np.ndarray
    loop: bool = False


def optimize(raw_poses, edges):
    raw = np.asarray(raw_poses)
    if len(raw) < 2:
        return raw.copy()
    first = np.array([edge.start for edge in edges])
    second = np.array([edge.end for edge in edges])
    measured = np.array([edge.transform for edge in edges])
    sigma = np.array([edge.sigma for edge in edges])
    robust = np.array([edge.loop for edge in edges])
    pattern = lil_matrix((4 * len(edges), 4 * (len(raw) - 1)), dtype=bool)
    for row, edge in enumerate(edges):
        for node in (edge.start, edge.end):
            if node:
                pattern[4*row:4*row+4, 4*(node-1):4*node] = True

    def residual(flat):
        poses = np.vstack((raw[0], flat.reshape(-1, 4)))
        a, b = poses[first], poses[second]
        error = np.column_stack((rotate(b[:, :3] - a[:, :3], -a[:, 3]) - measured[:, :3],
                                 wrap(b[:, 3] - a[:, 3] - measured[:, 3]))) / sigma
        # Cauchy loss on the normalized norm of each loop. Consecutive odometry
        # constraints retain their Gaussian least-squares cost.
        norm2 = np.sum(error[robust] ** 2, axis=1)
        scale2 = 16
        weights = np.sqrt(np.log1p(norm2 / scale2) * scale2 / np.maximum(norm2, 1e-12))
        error[robust] *= np.where(norm2 > 1e-12, weights, 1)[:, None]
        return error.ravel()

    result = least_squares(residual, raw[1:].ravel(), jac_sparsity=pattern.tocsr(),
                           max_nfev=55, ftol=1e-7)
    optimized = np.vstack((raw[0], result.x.reshape(-1, 4)))
    optimized[:, 3] = wrap(optimized[:, 3])
    return optimized
