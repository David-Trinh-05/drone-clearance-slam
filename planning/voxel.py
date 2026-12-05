"""Bounded 3-D occupancy grid, Euclidean distance field and fixed-margin A*."""
from dataclasses import dataclass
import heapq
import itertools
import math

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree


STEPS = ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))


class Occupancy:
    def __init__(self, origin, shape, resolution):
        self.origin = np.asarray(origin, dtype=float)
        self.resolution = resolution
        self.shape = tuple(shape)
        self.evidence = np.zeros(shape, dtype=np.int8)
        self.updates = 0
        self.last_hit_ns = np.zeros(shape, dtype=np.int64)

    def indices(self, points):
        return np.floor((points - self.origin) / self.resolution).astype(int)

    def centers(self, indices):
        return self.origin + (np.asarray(indices) + 0.5) * self.resolution

    def integrate(self, sensor, returns, stamp_ns=0):
        """Carve free voxels on each ray and mark in-bounds endpoints as occupied."""
        returns = np.asarray(returns)
        rays = returns[np.isfinite(returns).all(axis=1)] - sensor
        lengths = np.linalg.norm(rays, axis=1)
        step = self.resolution / 2
        valid_rays = lengths >= step
        rays, lengths = rays[valid_rays], lengths[valid_rays]
        if not len(rays):
            return

        hit = np.zeros(self.shape, dtype=bool)
        seen = np.zeros_like(hit)
        self.mark(hit, sensor + rays)
        # Batch the range samples to cap temporary array size.
        for offset in range(0, len(rays), 512):
            direction = rays[offset:offset + 512]
            distance = lengths[offset:offset + 512]
            samples = np.arange(0, distance.max(), step)
            ray, sample = np.nonzero(samples[None, :] < distance[:, None] - step)
            coordinates = sensor + direction[ray] * (samples[sample] / distance[ray])[:, None]
            self.mark(seen, coordinates)

        seen &= ~hit
        self.evidence[seen] = np.maximum(-8, self.evidence[seen] - 1)
        self.evidence[hit] = np.clip(self.evidence[hit] + 4, 2, 8)
        self.last_hit_ns[hit] = stamp_ns
        self.updates += 1

    def mark(self, mask, points):
        indices = self.indices(points)
        inside = ((indices >= 0) & (indices < self.shape)).all(axis=1)
        mask[tuple(indices[inside].T)] = True

    def snapshot(self):
        occupied = self.evidence >= 2
        free = self.evidence < 0
        if np.any(occupied):
            esdf = distance_transform_edt(~occupied, sampling=self.resolution)
            penetration = distance_transform_edt(occupied, sampling=self.resolution)
            esdf[occupied] = -penetration[occupied]
        else:
            esdf = np.full(self.shape, np.inf)
        return DistanceField(self, free, occupied, esdf)


class DistanceField:
    def __init__(self, grid, free, occupied, esdf):
        self.grid = grid
        self.free = free
        self.occupied = occupied
        self.esdf = esdf
        self.obstacles = cKDTree(grid.centers(np.argwhere(occupied)))

    def segment_is_clear(self, start, finish, radius):
        # Sample poses and pad each query by half a sample interval.
        grid = self.grid
        length = np.linalg.norm(np.asarray(finish) - start)
        count = max(1, math.ceil(length / (grid.resolution / 2)))
        samples = np.linspace(start, finish, count + 1)
        indices = grid.indices(samples)
        if not (((indices >= 0) & (indices < grid.shape)).all() and self.free[tuple(indices.T)].all()):
            return False
        padding = length / (2 * count)
        half_voxel = grid.resolution / 2
        upper = grid.origin + np.asarray(grid.shape) * grid.resolution
        if (np.minimum(samples - grid.origin, upper - samples) < radius + padding).any():
            return False
        # Use the ESDF as a fast conservative bound. For close queries measure
        # distance to the actual voxel boxes to avoid inflating diagonal edges.
        offset = np.linalg.norm(samples - grid.centers(indices), axis=1)
        bound = self.esdf[tuple(indices.T)] - offset - math.sqrt(3) * half_voxel
        nearby = radius + padding + math.sqrt(3) * half_voxel
        for point in samples[bound < radius + padding]:
            neighbors = self.obstacles.query_ball_point(point, nearby)
            delta = np.maximum(0, np.abs(self.obstacles.data[neighbors] - point) - half_voxel)
            if np.any(np.linalg.norm(delta, axis=1) < radius + padding):
                return False
        return True


@dataclass
class Plan:
    target: np.ndarray
    path: list
    expanded: int
    reaches_goal: bool


def plan(field, start, goal, radius, height_limits=(1.2, 2.0), budget=6000, lookahead=1.0):
    """Find a 3-D route over observed free cells, with an observed partial path if needed."""
    grid = field.grid
    start, goal = np.asarray(start), np.asarray(goal)
    step_length = grid.resolution
    direct_distance = np.linalg.norm(goal - start)
    if direct_distance <= lookahead and field.segment_is_clear(start, goal, radius):
        return Plan(goal, [start, goal], 0, True)

    first = tuple(grid.indices(start))
    last = tuple(grid.indices(goal))
    if not field.segment_is_clear(start, grid.centers(first), radius):
        return None

    # Reject grid centers that are too close even to an occupied voxel center.
    allowed = field.free & (field.esdf >= radius)
    z = grid.centers(np.column_stack([np.zeros(grid.shape[2]), np.zeros(grid.shape[2]),
                                    np.arange(grid.shape[2])]))[:, 2]
    allowed[:, :, (z < height_limits[0]) | (z > height_limits[1])] = False
    threshold = radius + math.sqrt(3) * step_length / 2 + step_length / 2
    # Clear edges far from obstacles with a Lipschitz bound. Check close edges
    # against the same geometry used for shortcutting.
    def heuristic(cell):
        return math.dist(grid.centers(cell), goal)

    serial = itertools.count()
    queue = [(heuristic(first), next(serial), first)]
    costs = {first: 0.0}
    previous = {first: None}
    visited = set()
    best = first
    best_distance = heuristic(first)
    while queue and len(visited) < budget:
        _, _, cell = heapq.heappop(queue)
        if cell in visited:
            continue
        visited.add(cell)
        distance = heuristic(cell)
        if distance < best_distance:
            best, best_distance = cell, distance
        if cell == last:
            break
        for step in STEPS:
            neighbor = tuple(a + b for a, b in zip(cell, step))
            if any(i < 0 or i >= n for i, n in zip(neighbor, grid.shape)) or not allowed[neighbor]:
                continue
            cost = costs[cell] + step_length
            if cost >= costs.get(neighbor, math.inf):
                continue
            if min(field.esdf[cell], field.esdf[neighbor]) < threshold:
                if not field.segment_is_clear(grid.centers(cell), grid.centers(neighbor), radius):
                    continue
            costs[neighbor], previous[neighbor] = cost, cell
            heapq.heappush(queue, (cost + heuristic(neighbor), next(serial), neighbor))

    reaches_goal = best == last and field.segment_is_clear(grid.centers(best), goal, radius)
    if best == first and not reaches_goal:
        return None
    path = [grid.centers(best)]
    cursor = best
    while previous[cursor] is not None:
        cursor = previous[cursor]
        path.append(grid.centers(cursor))
    path = [start, *reversed(path)]
    if reaches_goal:
        path.append(goal)
    for target in reversed(path[1:]):
        if np.linalg.norm(target - start) <= lookahead and field.segment_is_clear(start, target, radius):
            return Plan(target, path, len(visited), reaches_goal)
    return None
