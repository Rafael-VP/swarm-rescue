"""
RescueDrone: explore, find injured people, carry them to the rescue center,
and park in the return area before time runs out.

Design notes
- The drone never rotates while flying: it moves sideways and backwards with
  the lateral and forward thrusters instead. Its heading therefore stays
  exact even where GPS and compass are cut (see rescue_localizer).
- One cost-distance field from the drone's cell, recomputed every few steps,
  drives exploration, rescue and the return home (see rescue_planner).
- Every sensor read is checked for None, and control() never raises: an
  unexpected error stops the drone for one step instead of crashing the run.
"""
import math
from enum import Enum
from typing import Dict, List, Optional, Tuple

import numpy as np

from swarm_rescue.simulation.drone.controller import CommandsDict
from swarm_rescue.simulation.drone.drone_abstract import DroneAbstract
from swarm_rescue.simulation.ray_sensors.drone_semantic_sensor import DroneSemanticSensor
from swarm_rescue.simulation.utils.misc_data import MiscData

from swarm_rescue.solutions.rescue_grid import OccupancyGrid
from swarm_rescue.solutions.rescue_localizer import Localizer
from swarm_rescue.solutions.rescue_planner import Planner

TypeEntity = DroneSemanticSensor.TypeEntity


def _wrap(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


class State(Enum):
    EXPLORE = 1
    GO_TO_WOUNDED = 2
    GRASP = 3
    TO_RESCUE = 4
    DROP = 5
    GO_HOME = 6
    PARKED = 7


class Wounded:
    """A person seen by this drone and not yet rescued."""

    __slots__ = ("pos", "last_seen", "banned_until")

    def __init__(self, pos: np.ndarray, step: int) -> None:
        self.pos = pos
        self.last_seen = step
        self.banned_until = -1


class RescueDrone(DroneAbstract):
    V_MAX = 8.0                 # px per step in free flight
    V_GRASP = 4.0
    REPLAN_EVERY = 10
    CARRY_SPEED = 3.2           # px per step, for the time budget
    FREE_SPEED = 6.0
    HOME_MARGIN_STEPS = 80
    WALL_REPULSION_RANGE = 30.0
    DRONE_REPULSION_RANGE = 45.0

    def __init__(self,
                 identifier: Optional[int] = None,
                 misc_data: Optional[MiscData] = None,
                 **kwargs) -> None:
        super().__init__(identifier=identifier,
                         misc_data=misc_data,
                         display_lidar_graph=False,
                         **kwargs)
        self.max_steps = 7200
        self.max_walltime: Optional[float] = None
        size = None
        if misc_data is not None:
            if misc_data.max_timestep_limit:
                self.max_steps = int(misc_data.max_timestep_limit)
            self.max_walltime = misc_data.max_walltime_limit
            size = misc_data.size_area

        self.loc = Localizer()
        self.grid = OccupancyGrid(size)
        self.planner = Planner(self.grid)
        self.banned = np.zeros((self.grid.ny, self.grid.nx), dtype=bool)

        self.state = State.EXPLORE
        self.state_since = 0
        self.home: Optional[np.ndarray] = None
        self.rc_points: Dict[Tuple[int, int], np.ndarray] = {}
        self.wounded: List[Wounded] = []
        self.target: Optional[Wounded] = None
        self.detections: List[np.ndarray] = []
        self.rescued = 0
        self.must_go_home = False
        self.explore_done = False
        self._no_frontier = 0

        self.path: List[np.ndarray] = []
        self.goal_cell: Optional[Tuple[int, int]] = None
        self.last_plan = -1000

        self._rotating = False
        self._rng = np.random.default_rng(
            identifier if isinstance(identifier, int) else 0)
        self._stuck_ref = None
        self._stuck_ref_step = 0
        self._escape_until = -1
        self._escape_dir = np.zeros(2)
        self.errors = 0

    # ------------------------------------------------------------------ #
    # Simulator interface
    # ------------------------------------------------------------------ #
    def define_message_for_all(self):
        try:
            return (self.identifier, (self.loc.x, self.loc.y), self.state.value)
        except Exception:
            return None

    def control(self) -> CommandsDict:
        try:
            return self._control()
        except Exception:
            self.errors += 1
            carrying = False
            try:
                carrying = len(self.grasped_wounded_persons()) > 0
            except Exception:
                pass
            self._rotating = False
            return {"forward": 0.0, "lateral": 0.0, "rotation": 0.0,
                    "grasper": 1 if carrying else 0}

    # ------------------------------------------------------------------ #
    # Main loop
    # ------------------------------------------------------------------ #
    def _control(self) -> CommandsDict:
        step = int(self.elapsed_timestep)

        gps = self.measured_gps_position()
        compass = self.measured_compass_angle()
        odom = self.odometer_values()
        odom = None if odom is None else np.asarray(odom, dtype=float)
        semantic = self.semantic_values() or []
        lidar = self.lidar_values()
        angles = self.lidar_rays_angles()
        if lidar is not None:
            lidar = np.asarray(lidar, dtype=float)
            angles = np.asarray(angles, dtype=float)
        carrying = len(self.grasped_wounded_persons()) > 0

        self.loc.update(gps, compass, odom, self._rotating, carrying,
                        self._wall_rays(lidar, angles, semantic), angles)
        pos = self.loc.pos
        theta = self.loc.theta
        if self.home is None:
            self.home = pos.copy()

        if lidar is not None:
            ignore = self._drone_ray_mask(lidar, angles, semantic)
            weight = 1.0 if self.loc.has_gps else 0.5
            self.grid.update(pos, theta, lidar, angles, weight, ignore)

        self._read_semantic(semantic, pos, theta, step)
        self._update_state(step, pos, carrying)
        return self._act(step, pos, theta, carrying, lidar, angles, semantic)

    # ------------------------------------------------------------------ #
    # Perception
    # ------------------------------------------------------------------ #
    def _wall_rays(self, lidar, angles, semantic) -> Optional[np.ndarray]:
        """Lidar distances with rays that hit drones or people pushed to max range."""
        if lidar is None:
            return None
        out = lidar.copy()
        for d in semantic:
            if d.entity_type in (TypeEntity.DRONE, TypeEntity.WOUNDED_PERSON):
                m = (np.abs(_wrap(angles - d.angle)) < 0.25) & (np.abs(lidar - d.distance) < 30.0)
                out[m] = 300.0
        return out

    @staticmethod
    def _drone_ray_mask(lidar, angles, semantic) -> Optional[np.ndarray]:
        mask = None
        for d in semantic:
            if d.entity_type != TypeEntity.DRONE:
                continue
            m = (np.abs(_wrap(angles - d.angle)) < 0.2) & (np.abs(lidar - d.distance) < 30.0)
            mask = m if mask is None else (mask | m)
        return mask

    def _read_semantic(self, semantic, pos, theta, step) -> None:
        seen_now: List[np.ndarray] = []
        grasped_now: List[np.ndarray] = []
        for d in semantic:
            a = theta + d.angle
            world = pos + d.distance * np.array([math.cos(a), math.sin(a)])
            if d.entity_type == TypeEntity.RESCUE_CENTER:
                key = (int(world[0] // 8), int(world[1] // 8))
                if key not in self.rc_points and len(self.rc_points) < 400:
                    self.rc_points[key] = world
            elif d.entity_type == TypeEntity.WOUNDED_PERSON:
                if d.grasped:
                    grasped_now.append(world)
                else:
                    seen_now.append(world)

        clusters: List[np.ndarray] = []
        counts: List[int] = []
        for w in seen_now:
            for i, c in enumerate(clusters):
                if np.linalg.norm(w - c) < 30.0:
                    clusters[i] = (c * counts[i] + w) / (counts[i] + 1)
                    counts[i] += 1
                    break
            else:
                clusters.append(w)
                counts.append(1)
        self.detections = clusters

        for c in clusters:
            best, best_d = None, 50.0
            for w in self.wounded:
                dd = float(np.linalg.norm(w.pos - c))
                if dd < best_d:
                    best, best_d = w, dd
            if best is None:
                self.wounded.append(Wounded(c.copy(), step))
            else:
                best.pos = c.copy()
                best.last_seen = step

        # Someone else holds them, or they are gone from where we expected.
        for w in list(self.wounded):
            near_grasped = any(np.linalg.norm(w.pos - g) < 40.0 for g in grasped_now)
            close = np.linalg.norm(w.pos - pos) < 90.0
            if near_grasped or (close and step - w.last_seen > 30):
                self._forget(w)

    def _forget(self, w: Wounded) -> None:
        if w in self.wounded:
            self.wounded.remove(w)
        if self.target is w:
            self.target = None

    # ------------------------------------------------------------------ #
    # Time budget
    # ------------------------------------------------------------------ #
    def _steps_left(self, step: int) -> float:
        left = float(self.max_steps - step)
        wall = float(self.elapsed_walltime or 0.0)
        if self.max_walltime and wall > 10.0 and step > 0:
            rate = step / wall
            left = min(left, (self.max_walltime - wall) * rate * 0.9)
        return left

    def _eta_home(self, pos, carrying: bool) -> float:
        speed = self.CARRY_SPEED if carrying else self.FREE_SPEED
        dist = float("inf")
        if self.planner.cum is not None and self.home is not None:
            dist = self.planner.cost_to(self.grid.cell_of(self.home)) * self.grid.CELL
        if not np.isfinite(dist):
            dist = 1.5 * float(np.linalg.norm(self.home - pos))
        return dist / speed * 1.15 + self.HOME_MARGIN_STEPS

    # ------------------------------------------------------------------ #
    # Decisions
    # ------------------------------------------------------------------ #
    def _choose_wounded(self, step: int, pos) -> Optional[Wounded]:
        best, best_cost = None, float("inf")
        for w in self.wounded:
            if w.banned_until > step:
                continue
            cost = float(np.linalg.norm(w.pos - pos))
            if self.planner.cum is not None:
                cell = self.planner.best_cell_near(w.pos, 45.0)
                if cell is not None:
                    cost = self.planner.cost_to(cell) * self.grid.CELL
            if cost < best_cost:
                best, best_cost = w, cost
        return best

    def _ban_target(self, step: int, duration: int = 400) -> None:
        if self.target is not None:
            self.target.banned_until = step + duration
        self.target = None

    def _set_state(self, new: State, step: int) -> None:
        if new != self.state:
            self.state = new
            self.state_since = step
            self.path = []
            self.goal_cell = None
            self.last_plan = -1000

    def _update_state(self, step: int, pos, carrying: bool) -> None:
        s = self.state
        elapsed = step - self.state_since

        if (not self.must_go_home and s not in (State.GO_HOME, State.PARKED)
                and self._steps_left(step) < self._eta_home(pos, carrying)):
            self.must_go_home = True
            if s not in (State.TO_RESCUE, State.DROP):
                s = State.TO_RESCUE if carrying else State.GO_HOME

        if s == State.EXPLORE:
            if carrying:
                s = State.TO_RESCUE
            else:
                tgt = self._choose_wounded(step, pos)
                if tgt is not None:
                    self.target = tgt
                    s = State.GO_TO_WOUNDED
                elif self.explore_done:
                    s = State.GO_HOME
        elif s == State.GO_TO_WOUNDED:
            if carrying:
                s = State.TO_RESCUE
            elif self.target is None or self.target not in self.wounded:
                s = State.EXPLORE
            elif np.linalg.norm(self.target.pos - pos) < 60.0:
                s = State.GRASP
            elif elapsed > 700:
                self._ban_target(step)
                s = State.EXPLORE
        elif s == State.GRASP:
            if carrying:
                s = State.TO_RESCUE
            elif self.target is None or self.target not in self.wounded:
                s = State.EXPLORE
            elif elapsed > 200:
                self._ban_target(step)
                s = State.EXPLORE
            elif np.linalg.norm(self.target.pos - pos) > 120.0:
                s = State.GO_TO_WOUNDED
        elif s == State.TO_RESCUE:
            if not carrying:
                s = State.GO_HOME if self.must_go_home else State.EXPLORE
            elif self.rc_points and self._dist_to_rc(pos) < 55.0:
                s = State.DROP
        elif s == State.DROP:
            if not carrying:
                self.rescued += 1
                if self.target is not None:
                    self._forget(self.target)
                s = State.GO_HOME if self.must_go_home else State.EXPLORE
            elif elapsed > 250:
                s = State.TO_RESCUE
        elif s == State.GO_HOME:
            if carrying:
                s = State.TO_RESCUE
            elif np.linalg.norm(self.home - pos) < 20.0:
                s = State.PARKED
        elif s == State.PARKED:
            if carrying:
                s = State.TO_RESCUE
            elif not self.must_go_home:
                tgt = self._choose_wounded(step, pos)
                if tgt is not None:
                    self.target = tgt
                    s = State.GO_TO_WOUNDED

        self._set_state(s, step)

    def _dist_to_rc(self, pos) -> float:
        if not self.rc_points:
            return float("inf")
        pts = np.array(list(self.rc_points.values()))
        return float(np.min(np.linalg.norm(pts - pos, axis=1)))

    def _nearest_rc(self, pos) -> Optional[np.ndarray]:
        if not self.rc_points:
            return None
        pts = np.array(list(self.rc_points.values()))
        return pts[int(np.argmin(np.linalg.norm(pts - pos, axis=1)))]

    # ------------------------------------------------------------------ #
    # Goals
    # ------------------------------------------------------------------ #
    def _goal_cell(self, step: int, pos) -> Optional[Tuple[int, int]]:
        s = self.state
        p = self.planner
        if s == State.EXPLORE:
            return self._frontier_goal(pos)
        if s == State.GO_TO_WOUNDED and self.target is not None:
            return p.best_cell_near(self.target.pos, 45.0) or p.best_cell_near(self.target.pos, 90.0)
        if s == State.TO_RESCUE:
            if not self.rc_points:
                return p.best_cell_near(self.home, 30.0)
            pts = list(self.rc_points.values())
            if len(pts) > 12:
                idx = np.linspace(0, len(pts) - 1, 12).astype(int)
                pts = [pts[i] for i in idx]
            best, best_cost = None, float("inf")
            for q in pts:
                cell = p.best_cell_near(q, 40.0)
                if cell is not None and p.cost_to(cell) < best_cost:
                    best, best_cost = cell, p.cost_to(cell)
            return best
        if s == State.GO_HOME:
            return p.best_cell_near(self.home, 20.0) or p.best_cell_near(self.home, 60.0)
        return None

    def _frontier_goal(self, pos) -> Optional[Tuple[int, int]]:
        frontier = self.grid.frontier() & ~self.banned
        cum = self.planner.cum
        if cum is None:
            return None
        cand = np.where(frontier & np.isfinite(cum), cum, np.inf)
        if not np.isfinite(cand).any():
            # The map starts empty: only call exploration finished after
            # several plans in a row found nothing left.
            self._no_frontier += 1
            if self._no_frontier >= 3 and self.elapsed_timestep > 50:
                self.explore_done = True
            return None
        self._no_frontier = 0
        self.explore_done = False
        i = int(np.argmin(cand))
        best = (i // self.grid.nx, i % self.grid.nx)
        if (self.goal_cell is not None and frontier[self.goal_cell]
                and np.isfinite(cum[self.goal_cell])
                and cum[self.goal_cell] <= 1.25 * cand[best] + 5.0):
            return self.goal_cell
        return best

    def _ban_around(self, cell: Tuple[int, int], radius: int = 3) -> None:
        r, c = cell
        self.banned[max(r - radius, 0):r + radius + 1, max(c - radius, 0):c + radius + 1] = True

    # ------------------------------------------------------------------ #
    # Motion
    # ------------------------------------------------------------------ #
    def _act(self, step, pos, theta, carrying, lidar, angles, semantic) -> CommandsDict:
        s = self.state
        v_des = np.zeros(2)
        rotation = 0.0
        grasper = 1 if carrying else 0
        nav_states = (State.EXPLORE, State.GO_TO_WOUNDED, State.TO_RESCUE, State.GO_HOME)

        if s in nav_states and (step - self.last_plan >= self.REPLAN_EVERY or not self.path):
            self.planner.refresh()
            self.planner.plan_from(pos)
            self.last_plan = step
            goal = self._goal_cell(step, pos)
            self.goal_cell = goal
            self.path = self.planner.path_to(goal) if goal is not None else []
            if goal is None and s == State.GO_TO_WOUNDED:
                self._ban_target(step, 300)

        if s in nav_states:
            if self.path:
                vmax = self.V_MAX
                v_des = self._follow_path(pos, vmax, slow_at_end=(s == State.GO_HOME))
            elif s == State.GO_HOME:
                v_des = self._toward(pos, self.home, 4.0)
            elif s == State.TO_RESCUE and not self.rc_points:
                v_des = self._toward(pos, self.home, 4.0)
            if s == State.EXPLORE and self.goal_cell is not None:
                gx, gy = self.grid.to_world(*self.goal_cell)
                if math.hypot(gx - pos[0], gy - pos[1]) < 20.0:
                    self._ban_around(self.goal_cell)
                    self.path = []
            if s == State.GO_TO_WOUNDED and self.target is not None:
                if np.linalg.norm(self.target.pos - pos) < 90.0:
                    grasper = 1

        elif s == State.GRASP:
            grasper = 1
            aim = self.target.pos if self.target is not None else pos
            if self.detections:
                ds = [np.linalg.norm(d - aim) for d in self.detections]
                k = int(np.argmin(ds))
                if ds[k] < 80.0:
                    aim = self.detections[k]
            dist = float(np.linalg.norm(aim - pos))
            v_des = self._toward(pos, aim, min(self.V_GRASP, 0.3 * dist + 1.5))

        elif s == State.DROP:
            # Press against the rescue center, aiming at its middle so the
            # drone lands on a face rather than a corner, and spin: the
            # carried person swings around the drone into the center.
            grasper = 1
            if self.rc_points:
                center = np.mean(np.array(list(self.rc_points.values())), axis=0)
                v_des = self._toward(pos, center, 3.0)
                if self._dist_to_rc(pos) < 35.0:
                    rotation = 1.0

        elif s == State.PARKED:
            err = self.home - pos
            n = float(np.linalg.norm(err))
            if n > 6.0:
                v_des = err / n * min(1.5, 0.15 * n)

        if s not in (State.GRASP, State.DROP, State.PARKED) and lidar is not None:
            v_des = v_des + self._wall_repulsion(lidar, angles, theta)
        v_des = v_des + self._drone_repulsion(semantic, theta)

        v_des = self._unstick(step, pos, v_des, s in nav_states)

        self._rotating = rotation != 0.0
        forward, lateral = self._to_thrust(v_des, theta)
        return {"forward": forward, "lateral": lateral,
                "rotation": rotation, "grasper": grasper}

    def _toward(self, pos, point, speed: float) -> np.ndarray:
        d = np.asarray(point, dtype=float) - pos
        n = float(np.linalg.norm(d))
        if n < 1e-6:
            return np.zeros(2)
        return d / n * speed

    def _follow_path(self, pos, vmax: float, slow_at_end: bool) -> np.ndarray:
        path = self.path
        head = min(len(path), 25)
        dists = [float(np.linalg.norm(path[i] - pos)) for i in range(head)]
        i0 = int(np.argmin(dists))
        path = path[i0:]
        self.path = path
        target = path[min(1, len(path) - 1)]
        for j in range(min(len(path) - 1, 18), 0, -1):
            if (np.linalg.norm(path[j] - pos) <= 140.0
                    and self.planner.segment_clear(pos, path[j], 18.0)):
                target = path[j]
                break
        clear = self.planner.clearance_at(pos)
        speed = vmax * float(np.clip((clear - 8.0) / 32.0, 0.4, 1.0))
        if slow_at_end:
            speed = min(speed, 0.2 * float(np.linalg.norm(path[-1] - pos)) + 0.8)
        return self._toward(pos, target, speed)

    def _wall_repulsion(self, lidar, angles, theta) -> np.ndarray:
        close = lidar < self.WALL_REPULSION_RANGE
        if not np.any(close):
            return np.zeros(2)
        mag = (self.WALL_REPULSION_RANGE - lidar[close]) / self.WALL_REPULSION_RANGE
        a = angles[close] + theta
        push = -np.array([np.sum(mag * np.cos(a)), np.sum(mag * np.sin(a))])
        n = float(np.linalg.norm(push))
        if n < 1e-6:
            return np.zeros(2)
        return push / n * 4.0 * float(np.max(mag))

    def _drone_repulsion(self, semantic, theta) -> np.ndarray:
        push = np.zeros(2)
        for d in semantic:
            if d.entity_type != TypeEntity.DRONE or d.distance > self.DRONE_REPULSION_RANGE:
                continue
            a = theta + d.angle
            mag = (self.DRONE_REPULSION_RANGE - d.distance) / self.DRONE_REPULSION_RANGE
            push -= 3.0 * mag * np.array([math.cos(a), math.sin(a)])
        return push

    def _unstick(self, step, pos, v_des, navigating: bool) -> np.ndarray:
        if step < self._escape_until:
            return self._escape_dir * 4.0
        if not navigating:
            self._stuck_ref = None
            return v_des
        if self._stuck_ref is None:
            self._stuck_ref, self._stuck_ref_step = pos.copy(), step
            return v_des
        if step - self._stuck_ref_step >= 40:
            moved = float(np.linalg.norm(pos - self._stuck_ref))
            self._stuck_ref, self._stuck_ref_step = pos.copy(), step
            if moved < 10.0:
                if self.state == State.EXPLORE and self.goal_cell is not None:
                    self._ban_around(self.goal_cell)
                ang = self._rng.uniform(-math.pi, math.pi)
                self._escape_dir = np.array([math.cos(ang), math.sin(ang)])
                self._escape_until = step + 15
                self.path = []
        return v_des

    def _to_thrust(self, v_des, theta) -> Tuple[float, float]:
        v = self.loc.vel
        f = v_des / 11.0 + (v_des - v) * 0.25
        n = float(np.linalg.norm(f))
        if n > 1.0:
            f = f / n
        c, s = math.cos(theta), math.sin(theta)
        forward = float(f[0] * c + f[1] * s)
        lateral = float(-f[0] * s + f[1] * c)
        return (float(np.clip(forward, -1.0, 1.0)), float(np.clip(lateral, -1.0, 1.0)))
