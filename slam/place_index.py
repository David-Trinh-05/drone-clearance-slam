"""Causal LiDAR retrieval with polar height images and exhaustive circular yaw matching."""

from dataclasses import dataclass

import numpy as np

from slam.geometry_candidates import descriptor

RINGS, SECTORS = 20, 60
RADIUS, HEIGHT = 80.0, 2.0
EXCLUDE_S = 20.0
SHORTLIST = 20
METHODS = ("radial", "ring", "fixed", "context", "exhaustive")


def encode(scan):
    """Return a height image and a rotation-invariant radial-height histogram."""
    points = np.asarray(scan, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError("expected finite xyz points")
    r = np.hypot(points[:, 0], points[:, 1])
    keep = (r > 0) & (r < RADIUS)
    xyz = points[keep]
    ring = np.floor(r[keep] * (RINGS / RADIUS)).astype(int)
    sector = np.floor(np.arctan2(xyz[:, 1], xyz[:, 0]) * (SECTORS / (2 * np.pi))).astype(int) % SECTORS
    image = np.zeros((RINGS, SECTORS), dtype=np.float32)
    np.maximum.at(image, (ring, sector), xyz[:, 2] + HEIGHT)
    return image, descriptor(xyz)


def spectrum(images):
    x = np.asarray(images, dtype=float)
    norms = np.linalg.norm(x, axis=-2, keepdims=True)
    valid = norms > 0
    normalized = np.divide(x, norms, out=np.zeros_like(x), where=valid)
    return np.fft.rfft(np.concatenate([normalized, valid], axis=-2), axis=-1)


def similarities(bank, query):
    """Each column is a positive circular shift applied to the query."""
    cross = bank * query.conj()
    dots = np.fft.irfft(cross[:, :-1].sum(axis=1), n=SECTORS)
    shared = np.rint(np.fft.irfft(cross[:, -1], n=SECTORS))
    values = np.divide(dots, shared, out=np.zeros_like(dots), where=shared > 0)
    return np.clip(values, 0, 1).round(9)


@dataclass(frozen=True)
class Ranking:
    indices: np.ndarray
    scores: np.ndarray
    shifts: np.ndarray | None = None


def ranked(ids, values, shifts=None):
    order = np.lexsort((ids, -values))
    return Ranking(ids[order], values[order], None if shifts is None else shifts[order])


def yaw_deg(shift):
    return (int(shift) * 360 / SECTORS + 180) % 360 - 180


class PlaceIndex:
    """Batch feature storage with timestamp-restricted access to the historical prefix."""

    def __init__(self, stamps, images, histograms):
        self.times = np.asarray(stamps, dtype=float)
        if self.times.ndim != 1 or not np.isfinite(self.times).all() or np.any(np.diff(self.times) <= 0):
            raise ValueError("timestamps must increase")
        n = len(self.times)
        if images.shape != (n, RINGS, SECTORS) or histograms.shape != (n, 100):
            raise ValueError("incompatible feature dimensions")
        if not np.isfinite(images).all() or not np.isfinite(histograms).all() or np.any(images < 0):
            raise ValueError("invalid features")
        self.hist = histograms
        self.keys = images.mean(axis=2, dtype=float)
        self.bank = spectrum(images)

    def query(self, j, methods=METHODS):
        if not 0 <= j < len(self.times) or not set(methods) <= set(METHODS):
            raise ValueError("invalid request")
        n = int(np.searchsorted(self.times[:j], self.times[j] - EXCLUDE_S, side="right"))
        if not n:
            return {}
        ids = np.arange(n)
        out = {}
        if "radial" in methods:
            out["radial"] = ranked(ids, (self.hist[:n] @ self.hist[j]).round(9))
        if "ring" in methods or "context" in methods:
            ring = ranked(ids, -np.linalg.norm(self.keys[:n] - self.keys[j], axis=1))
            if "ring" in methods:
                out["ring"] = ring
            if "context" in methods:
                subset = ring.indices[:SHORTLIST]
                scores = similarities(self.bank[subset], self.bank[j])
                out["context"] = ranked(subset, scores.max(axis=1), scores.argmax(axis=1))
        if "fixed" in methods or "exhaustive" in methods:
            scores = similarities(self.bank[:n], self.bank[j])
            if "fixed" in methods:
                out["fixed"] = ranked(ids, scores[:, 0], np.zeros(n, dtype=int))
            if "exhaustive" in methods:
                out["exhaustive"] = ranked(ids, scores.max(axis=1), scores.argmax(axis=1))
        return out


def context_feature(scan):
    """Cache the ring key and FFT for one keyframe. Preserve PlaceIndex precision."""
    image, _ = encode(scan)
    return image.mean(axis=1, dtype=float), spectrum(image[None])[0]


def context_match(stamps, features, j):
    """Rank a causal shortlist without rebuilding the spectrum of the prefix."""
    if not 0 <= j < len(stamps) or len(stamps) != len(features):
        raise ValueError("invalid context query")
    n = int(np.searchsorted(stamps[:j], stamps[j] - EXCLUDE_S, side="right"))
    if not n:
        return None
    key, query = features[j]
    keys = np.stack([f[0] for f in features[:n]])
    distances = np.linalg.norm(keys - key, axis=1)
    subset = ranked(np.arange(n), -distances).indices[:SHORTLIST]
    scores = similarities(np.stack([features[i][1] for i in subset]), query)
    return ranked(subset, scores.max(axis=1), scores.argmax(axis=1))
