"""Offline policies based only on the two timestamps of each loop."""

from dataclasses import replace

import numpy as np

WINDOWS = (2, 5, 10)
PRIMARY = 5
SEEDS = range(32)


def neighbours(times, window):
    """Binary adjacency in paired time, including each observation itself."""
    t = np.asarray(times, dtype=float)
    if (
        t.ndim != 2
        or t.shape[1] != 2
        or not len(t)
        or not np.isfinite(t).all()
        or np.any(t[:, 0] >= t[:, 1])
        or not np.isfinite(window)
        or window < 0
    ):
        raise ValueError("expected finite ordered endpoint times and a nonnegative window")
    return np.max(np.abs(t[:, None, :] - t[None, :, :]), axis=2) <= window


def weights(times, window):
    """Return inverse neighbourhood sizes and a deterministic greedy subset."""
    times = np.asarray(times, dtype=float)
    adj = neighbours(times, window)
    keep = np.zeros(len(times), bool)
    for k in np.lexsort((times[:, 0], times[:, 1])):
        if not np.any(adj[k] & keep):
            keep[k] = True
    return 1.0 / adj.sum(axis=1), keep.astype(float)


def policies(times):
    n = len(times)
    yield "odometry", 0, None, np.zeros(n)
    yield "all", 0, None, np.ones(n)
    for w in WINDOWS:
        density, thin = weights(times, w)
        yield "density", w, None, density
        yield "uniform", w, None, np.full(n, density.mean())
        yield "thin", w, None, thin
        if w == PRIMARY:
            for seed in SEEDS:
                keep = np.zeros(n)
                keep[np.random.default_rng(seed).choice(n, int(thin.sum()), replace=False)] = 1
                yield "subset", w, seed, keep
                yield "shuffle", w, seed, np.random.default_rng(seed).permutation(density)


def apply(edges, factors):
    """Scale pre-switch information, preserving the full odometry chain."""
    factors = np.asarray(factors, dtype=float)
    if (
        factors.shape != (sum(e.loop for e in edges),)
        or not np.isfinite(factors).all()
        or np.any(factors < 0)
    ):
        raise ValueError("one finite nonnegative scale per loop required")
    it = iter(factors)
    output = []
    for edge in edges:
        if not edge.loop:
            output.append(edge)
        elif (scale := next(it)) > 0:
            output.append(replace(edge, sigma=edge.sigma / np.sqrt(scale)))
    return output


def moran(times, errors):
    """Global Moran's I and a descriptive central 95% permutation range."""
    adjacency = neighbours(times, PRIMARY)
    i, j = np.where(np.triu(adjacency, 1))
    values = np.asarray(errors, dtype=float)
    if values.shape != (len(times),) or not np.isfinite(values).all() or not len(i):
        raise ValueError("need finite errors with neighbouring pairs")
    centered = values - values.mean()
    variance = np.mean(centered**2)
    if not variance:
        raise ValueError("constant errors")

    def statistic(x):
        return np.mean(x[i] * x[j]) / variance

    rng = np.random.default_rng(2026)
    null = [statistic(rng.permutation(centered)) for _ in range(999)]
    low, high = np.percentile(null, [2.5, 97.5])
    return {
        "known": len(values),
        "links": len(i),
        "moran": statistic(centered),
        "null_low": low,
        "null_high": high,
    }
