"""
Occupancy and coverage grids built from the lidar.

- `logodds`: occupancy belief per cell (positive = wall, negative = free).
- `seen`: cells observed by a lidar ray within `COVER_RANGE` of the drone.
  The organizers score exploration as the free space within 200 px of the
  path the drones flew, so a cell counts as explored here only when the drone
  saw it from closer than that.
"""
import math
from typing import Optional, Tuple

import numpy as np

LIDAR_MAX_RANGE = 300.0


class OccupancyGrid:
    CELL = 8.0
    MARGIN = 40.0
    COVER_RANGE = 170.0
    L_FREE = 0.35
    L_OCC = 0.9
    L_MIN = -5.0
    L_MAX = 5.0
    OCC_THRESHOLD = 0.6
    FREE_THRESHOLD = -0.4

    def __init__(self, size_area: Optional[Tuple[float, float]]) -> None:
        if size_area is None:
            size_area = (3000.0, 3000.0)
        self.map_w = float(size_area[0])
        self.map_h = float(size_area[1])
        world_w = self.map_w + 2 * self.MARGIN
        world_h = self.map_h + 2 * self.MARGIN
        self.nx = int(math.ceil(world_w / self.CELL))
        self.ny = int(math.ceil(world_h / self.CELL))
        self.ox = -self.nx * self.CELL / 2.0   # world x of the left edge
        self.oy = self.ny * self.CELL / 2.0    # world y of the top edge
        self.logodds = np.zeros((self.ny, self.nx), dtype=np.float32)
        self.seen = np.zeros((self.ny, self.nx), dtype=bool)

        # Everything outside the playground is a wall.
        xs = self.ox + (np.arange(self.nx) + 0.5) * self.CELL
        ys = self.oy - (np.arange(self.ny) + 0.5) * self.CELL
        outside_x = np.abs(xs) > self.map_w / 2.0 - 2.0
        outside_y = np.abs(ys) > self.map_h / 2.0 - 2.0
        outside = outside_y[:, None] | outside_x[None, :]
        self.outside = outside
        self.logodds[outside] = self.L_MAX
        self.seen[outside] = True

        self._samples = np.arange(0.0, LIDAR_MAX_RANGE, self.CELL * 0.5)

    # ------------------------------------------------------------------ #
    # Coordinates
    # ------------------------------------------------------------------ #
    def to_cell(self, x, y):
        c = np.floor((np.asarray(x) - self.ox) / self.CELL).astype(int)
        r = np.floor((self.oy - np.asarray(y)) / self.CELL).astype(int)
        return r, c

    def cell_of(self, pos) -> Tuple[int, int]:
        r, c = self.to_cell(pos[0], pos[1])
        r = int(min(max(int(r), 0), self.ny - 1))
        c = int(min(max(int(c), 0), self.nx - 1))
        return r, c

    def to_world(self, r, c):
        x = self.ox + (np.asarray(c) + 0.5) * self.CELL
        y = self.oy - (np.asarray(r) + 0.5) * self.CELL
        return x, y

    def in_bounds(self, r, c):
        return (r >= 0) & (r < self.ny) & (c >= 0) & (c < self.nx)

    # ------------------------------------------------------------------ #
    # Masks
    # ------------------------------------------------------------------ #
    @property
    def occupied(self) -> np.ndarray:
        return self.logodds > self.OCC_THRESHOLD

    @property
    def free(self) -> np.ndarray:
        return self.logodds < self.FREE_THRESHOLD

    # ------------------------------------------------------------------ #
    # Update
    # ------------------------------------------------------------------ #
    def update(self, pos, theta: float, dists: np.ndarray, angles: np.ndarray,
               weight: float = 1.0, ignore: Optional[np.ndarray] = None) -> None:
        dists = np.asarray(dists, dtype=float)
        ang = np.asarray(angles, dtype=float) + theta
        cos_a = np.cos(ang)
        sin_a = np.sin(ang)
        px, py = float(pos[0]), float(pos[1])

        # Free space along every ray, up to just before the hit.
        s = self._samples[None, :]
        reach = np.minimum(dists, LIDAR_MAX_RANGE - 5.0)
        if ignore is not None:
            # A ray stopped by another drone still says the space before it
            # is free, but nothing about what lies behind.
            reach = np.where(ignore, np.maximum(dists - 25.0, 0.0), reach)
        free_mask = s < (reach[:, None] - self.CELL * 0.75)
        fx = px + s * cos_a[:, None]
        fy = py + s * sin_a[:, None]
        fr, fc = self.to_cell(fx[free_mask], fy[free_mask])
        ok = self.in_bounds(fr, fc)
        idx = np.unique(fr[ok] * self.nx + fc[ok])
        flat = self.logodds.reshape(-1)
        flat[idx] -= self.L_FREE * weight

        cover_mask = free_mask & (s <= self.COVER_RANGE)
        cr, cc = self.to_cell(fx[cover_mask], fy[cover_mask])
        ok = self.in_bounds(cr, cc)
        self.seen.reshape(-1)[np.unique(cr[ok] * self.nx + cc[ok])] = True

        # Walls where rays stop.
        hit = dists < LIDAR_MAX_RANGE - 15.0
        if ignore is not None:
            hit &= ~ignore
        if np.any(hit):
            hx = px + dists[hit] * cos_a[hit]
            hy = py + dists[hit] * sin_a[hit]
            hr, hc = self.to_cell(hx, hy)
            ok = self.in_bounds(hr, hc)
            hidx = np.unique(hr[ok] * self.nx + hc[ok])
            flat[hidx] += self.L_OCC * weight
            near = dists[hit][ok] <= self.COVER_RANGE
            self.seen.reshape(-1)[np.unique((hr[ok] * self.nx + hc[ok])[near])] = True

        # The drone's own cell is free.
        r0, c0 = self.cell_of(pos)
        self.logodds[r0, c0] = min(self.logodds[r0, c0], -1.0)

        np.clip(self.logodds, self.L_MIN, self.L_MAX, out=self.logodds)
        self.logodds[self.outside] = self.L_MAX

    # ------------------------------------------------------------------ #
    # Exploration
    # ------------------------------------------------------------------ #
    def frontier(self) -> np.ndarray:
        """Free, seen cells next to a cell that is neither seen nor a wall."""
        free = self.free
        target = ~self.seen & ~self.occupied
        near = np.zeros_like(target)
        near[1:, :] |= target[:-1, :]
        near[:-1, :] |= target[1:, :]
        near[:, 1:] |= target[:, :-1]
        near[:, :-1] |= target[:, 1:]
        return free & self.seen & near
