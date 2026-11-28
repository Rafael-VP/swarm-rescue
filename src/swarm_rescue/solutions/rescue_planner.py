"""
Path planning on the occupancy grid.

One cost-distance field is computed from the drone's cell each time it
replans (skimage's MCP, written in C). The same field answers every question
the drone asks: the path to a goal, the closest frontier, the cost to get
home.
"""
from typing import List, Optional, Tuple

import numpy as np
from scipy.ndimage import distance_transform_edt
from skimage.graph import MCP_Geometric

from swarm_rescue.solutions.rescue_grid import OccupancyGrid


class Planner:
    HARD_CLEARANCE = 16.0   # px: closer than this to a wall is forbidden
    SOFT_CLEARANCE = 42.0   # px: closer than this costs extra
    SOFT_PENALTY = 5.0
    UNKNOWN_COST = 1.6

    def __init__(self, grid: OccupancyGrid) -> None:
        self.grid = grid
        self.clearance = np.full((grid.ny, grid.nx), 1000.0)
        self.cost = np.ones((grid.ny, grid.nx))
        self.cum: Optional[np.ndarray] = None
        self._mcp: Optional[MCP_Geometric] = None
        self.start: Optional[Tuple[int, int]] = None

    def refresh(self, blocked: Optional[np.ndarray] = None) -> None:
        g = self.grid
        occ = g.occupied
        if blocked is not None:
            occ = occ | blocked
        self.clearance = distance_transform_edt(~occ) * g.CELL
        cost = np.ones((g.ny, g.nx))
        unknown = ~occ & ~g.free
        cost[unknown] = self.UNKNOWN_COST
        soft = np.clip((self.SOFT_CLEARANCE - self.clearance)
                       / (self.SOFT_CLEARANCE - self.HARD_CLEARANCE), 0.0, 1.0)
        cost += self.SOFT_PENALTY * soft
        cost[self.clearance < self.HARD_CLEARANCE] = np.inf
        self.cost = cost

    def plan_from(self, pos) -> None:
        g = self.grid
        r0, c0 = g.cell_of(pos)
        cost = self.cost.copy()
        # The drone may sit inside the forbidden band near a wall: let it out.
        r_lo, r_hi = max(r0 - 2, 0), min(r0 + 3, g.ny)
        c_lo, c_hi = max(c0 - 2, 0), min(c0 + 3, g.nx)
        patch = cost[r_lo:r_hi, c_lo:c_hi]
        patch[~np.isfinite(patch)] = 8.0
        cost[g.outside] = np.inf
        self._mcp = MCP_Geometric(cost)
        self.cum, _ = self._mcp.find_costs([(r0, c0)])
        self.start = (r0, c0)

    def reachable(self) -> np.ndarray:
        if self.cum is None:
            return np.zeros((self.grid.ny, self.grid.nx), dtype=bool)
        return np.isfinite(self.cum)

    def cost_to(self, cell: Tuple[int, int]) -> float:
        if self.cum is None:
            return float("inf")
        return float(self.cum[cell])

    def path_to(self, cell: Tuple[int, int]) -> List[np.ndarray]:
        if self._mcp is None or not np.isfinite(self.cum[cell]):
            return []
        cells = self._mcp.traceback(cell)
        rows = np.array([rc[0] for rc in cells])
        cols = np.array([rc[1] for rc in cells])
        xs, ys = self.grid.to_world(rows, cols)
        return [np.array([x, y]) for x, y in zip(xs, ys)]

    def best_cell_near(self, point, radius: float) -> Optional[Tuple[int, int]]:
        """Cheapest reachable cell within `radius` px of `point`."""
        if self.cum is None:
            return None
        g = self.grid
        r, c = g.cell_of(point)
        k = int(np.ceil(radius / g.CELL))
        r_lo, r_hi = max(r - k, 0), min(r + k + 1, g.ny)
        c_lo, c_hi = max(c - k, 0), min(c + k + 1, g.nx)
        sub = self.cum[r_lo:r_hi, c_lo:c_hi]
        rr, cc = np.mgrid[r_lo:r_hi, c_lo:c_hi]
        xs, ys = g.to_world(rr, cc)
        inside = (xs - point[0]) ** 2 + (ys - point[1]) ** 2 <= radius ** 2
        cand = np.where(inside & np.isfinite(sub), sub, np.inf)
        if not np.isfinite(cand).any():
            return None
        i = int(np.argmin(cand))
        return int(rr.reshape(-1)[i]), int(cc.reshape(-1)[i])

    def clearance_at(self, pos) -> float:
        return float(self.clearance[self.grid.cell_of(pos)])

    def segment_clear(self, a, b, margin: float) -> bool:
        """True when the straight segment a-b keeps `margin` px from walls."""
        a = np.asarray(a, dtype=float)
        b = np.asarray(b, dtype=float)
        length = float(np.linalg.norm(b - a))
        n = max(int(length / 4.0), 1)
        t = np.linspace(0.0, 1.0, n + 1)
        xs = a[0] + (b[0] - a[0]) * t
        ys = a[1] + (b[1] - a[1]) * t
        r, c = self.grid.to_cell(xs, ys)
        ok = self.grid.in_bounds(r, c)
        if not np.all(ok):
            return False
        return bool(np.all(self.clearance[r, c] >= margin))
