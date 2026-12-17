"""Sparse planar inverse sensor model for offline experiments."""
from collections import defaultdict

import numpy as np


def ray_cells(start, end):
    """Integer Bresenham cells, including origin and endpoint."""
    x, y = start
    x1, y1 = end
    dx, dy = abs(x1 - x), -abs(y1 - y)
    sx, sy = (1 if x < x1 else -1), (1 if y < y1 else -1)
    err = dx + dy
    while True:
        yield (x, y)
        if (x, y) == (x1, y1):
            break
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x += sx
        if e2 <= dx:
            err += dx
            y += sy


class Occupancy:
    """All endpoints are assumed to be finite hit returns; no max-range modeling."""

    def __init__(self, resolution=0.25, max_range=20.0):
        if not np.isfinite(resolution) or not np.isfinite(max_range):
            raise ValueError("nonfinite grid parameters")
        if resolution <= 0 or max_range <= 0 or max_range / resolution > 2000:
            raise ValueError("invalid grid parameters")
        self.resolution = resolution
        self.max_range = max_range
        self.log_odds = defaultdict(float)

    def update(self, origin, endpoints, weight=1.0):
        origin, endpoints = np.asarray(origin, dtype=float), np.asarray(endpoints, dtype=float)
        if origin.shape != (2,) or endpoints.ndim != 2 or endpoints.shape[1] != 2:
            raise ValueError("invalid ray geometry")
        if (not np.isfinite(origin).all() or not np.isfinite(endpoints).all()
                or not np.isfinite(weight) or not 0 < weight <= 1):
            raise ValueError("invalid ray or weight")
        start = tuple(np.floor(origin / self.resolution).astype(int))
        free, hit = set(), set()
        for p in endpoints:
            if np.linalg.norm(p - origin) > self.max_range:
                continue
            end = tuple(np.floor(p / self.resolution).astype(int))
            if end == start:
                continue
            path = list(ray_cells(start, end))
            free.update(path[:-1])
            hit.add(end)
        for key in free - hit:
            self.log_odds[key] = max(-5.0, self.log_odds[key] - 0.4 * weight)
        for key in hit:
            self.log_odds[key] = min(5.0, self.log_odds[key] + 0.85 * weight)

    def labels(self, margin=0.2):
        if not np.isfinite(margin) or margin <= 0:
            raise ValueError("invalid margin")
        occupied = {k for k, v in self.log_odds.items() if v >= margin}
        free = {k for k, v in self.log_odds.items() if v <= -margin}
        return occupied, free


def compare(prediction, reference):
    po, pf = prediction.labels()
    ro, rf = reference.labels()
    known = ro | rf
    return {
        "false_occupied_cells_on_reference_free": len(po & rf),
        "false_free_cells_on_reference_occupied": len(pf & ro),
        "reference_known_cells": len(known),
        "completeness": len((po | pf) & known) / len(known) if known else None,
        "unknown_reference_cells": len(known - po - pf),
        "predicted_cells_outside_reference": len((po | pf) - known),
        "occupied_iou": len(po & ro) / len(po | ro) if po | ro else None,
    }
