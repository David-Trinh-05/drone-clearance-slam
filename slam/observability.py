"""Local point-to-plane sensitivity in the anchor's gravity-aligned frame."""

from collections import deque

import numpy as np
from scipy.spatial import cKDTree

from slam.activation import EPS, HISTORY_S, MAX_M, YAW_RAD, compatible
from slam.graph import rotate

# Nominal 1-sigma perturbations in the xyz+yaw graph. These set the column units.
SIGMA = np.array([0.045, 0.045, 0.05, 0.035])
MIN_MATCHES = 80
FLOOR = 0.02
KNEE = 0.08


def jacobian(rotated_query, normals):
    """Differentiate n dot (Rz(yaw) q + t - p) holding correspondences fixed."""
    yaw = rotated_query[:, 0] * normals[:, 1] - rotated_query[:, 1] * normals[:, 0]
    return np.column_stack((normals, yaw))


def curvature(anchor, query, measurement, k=12):
    """Return dimensionless mean Gauss-Newton curvature and correspondence count."""
    if any(x.ndim != 2 or x.shape[1] != 3 or not np.isfinite(x).all() for x in (anchor, query)):
        raise ValueError("expected finite xyz scans")
    if np.shape(measurement) != (4,) or not np.isfinite(measurement).all():
        raise ValueError("invalid relative pose")
    if not isinstance(k, (int, np.integer)) or k < 3:
        raise ValueError("need at least three neighbors")
    if len(anchor) < k or len(query) == 0:
        return np.zeros((4, 4)), 0
    rotated = rotate(query, measurement[3])
    moved = rotated + measurement[:3]
    tree = cKDTree(anchor)
    distance, index = tree.query(moved)
    near = distance < 0.9
    ids, inverse = np.unique(index[near], return_inverse=True)
    targets = anchor[ids]
    distances, neighbors = tree.query(targets, k=k)
    patches = anchor[neighbors]
    centered = patches - patches.mean(axis=1, keepdims=True)
    values, vectors = np.linalg.eigh(centered.transpose(0, 2, 1) @ centered)
    planar = (distances[:, -1] <= 2.5) & (values[:, 1] > 1e-6) & (values[:, 0] <= 0.1 * values[:, 1])
    normal = vectors[inverse, :, 0]
    residual = np.sum(normal * (moved[near] - targets[inverse]), axis=1)
    use = planar[inverse] & (np.abs(residual) <= 0.25)
    jac = jacobian(rotated[near][use], normal[use]) * (SIGMA / 0.05)
    if len(jac) < MIN_MATCHES:
        return np.zeros((4, 4)), len(jac)
    return jac.T @ jac / len(jac), len(jac)


def spectrum(h):
    """Attenuate weak eigenmodes. The floor keeps the loop factor positive definite."""
    if np.shape(h) != (4, 4) or not np.isfinite(h).all() or not np.allclose(h, h.T, atol=1e-10, rtol=0):
        raise ValueError("invalid curvature")
    values, vectors = np.linalg.eigh(h)
    if values[0] < -1e-9:
        raise ValueError("negative curvature")
    values = np.maximum(0, values)
    gains = FLOOR + (1 - FLOOR) * values / (values + KNEE)
    return values, vectors, (vectors * gains) @ vectors.T


def vertical_support(events, weights, verified=None):
    """Look only at already released, vertically supported proposals."""
    history = deque()
    if verified is None:
        verified = np.ones(len(weights), dtype=bool)
    for event, weight, valid in zip(events, weights, verified, strict=True):
        p = event.proposal
        while history and p.release_s - history[0].release_s > HISTORY_S:
            history.popleft()
        if (
            not valid
            or p.query_s - p.anchor_s < 60
            or p.distance > MAX_M + EPS
            or abs(p.correction[3]) > YAW_RAD + EPS
            or abs(p.correction[2]) < 0.15 - EPS
            or weight[2, 2] < 0.50
        ):
            yield -1
            continue
        peer = next(
            (
                q.j
                for q in reversed(history)
                if compatible(p, q) and abs(p.correction[2] - q.correction[2]) <= 0.08 + EPS
            ),
            -1,
        )
        history.append(p)
        yield peer
