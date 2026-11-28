"""
Pose estimation from the drone's noisy sensors.

The drone never asks to rotate unless it has a reason to (the base sets the
angular velocity directly from the command, so a zero command keeps the
heading still). The estimator relies on this: while no rotation is commanded,
the heading only changes when the odometer reports a turn clearly larger than
its noise, so the heading does not drift inside a No-GPS zone.
"""
import math
from typing import Optional

import numpy as np

from swarm_rescue.simulation.utils.utils import normalize_angle


class Localizer:
    """Complementary filter over GPS, compass and odometer."""

    GPS_GAIN = 0.12
    GPS_GAIN_RECOVER = 0.35
    COMPASS_GAIN = 0.08
    COMPASS_GAIN_ROTATING = 0.3
    # Odometer heading noise is about 1 degree per step: a turn bigger than
    # three standard deviations is taken as real even without a command.
    UNCOMMANDED_TURN = math.radians(3.0)

    def __init__(self) -> None:
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.initialized = False
        self.steps_without_gps = 0

    @property
    def pos(self) -> np.ndarray:
        return np.array([self.x, self.y])

    @property
    def vel(self) -> np.ndarray:
        return np.array([self.vx, self.vy])

    @property
    def has_gps(self) -> bool:
        return self.steps_without_gps == 0

    # Wall-based heading correction (used only without compass): almost every
    # wall of the competition maps is horizontal or vertical.
    WALL_GAIN = 0.15
    WALL_MAX_CORRECTION = math.radians(12.0)
    WALL_MIN_SEGMENTS = 12
    WALL_MAX_SPREAD = math.radians(4.0)

    @staticmethod
    def wall_heading_offset(lidar: np.ndarray, angles: np.ndarray, theta: float) -> Optional[float]:
        """
        Angle to add to `theta` so the straight walls seen by the lidar line up
        with the x and y axes, or None when the scan does not show enough
        straight wall to be sure.
        """
        if lidar is None or len(lidar) < 15:
            return None
        d = np.asarray(lidar, dtype=float)
        a = np.asarray(angles, dtype=float)
        valid = d < 250.0
        x = d * np.cos(a)
        y = d * np.sin(a)
        k = 3  # window half-width: 7 consecutive rays
        n = len(d)
        idx = np.arange(k, n - k)
        win = idx[:, None] + np.arange(-k, k + 1)[None, :]
        ok = valid[win].all(axis=1)
        dw = d[win]
        ok &= (dw.max(axis=1) - dw.min(axis=1)) < 0.35 * dw.mean(axis=1) + 4.0
        if ok.sum() < Localizer.WALL_MIN_SEGMENTS:
            return None
        xw = x[win][ok]
        yw = y[win][ok]
        xm = xw - xw.mean(axis=1, keepdims=True)
        ym = yw - yw.mean(axis=1, keepdims=True)
        sxx = (xm * xm).sum(axis=1)
        syy = (ym * ym).sum(axis=1)
        sxy = (xm * ym).sum(axis=1)
        # Principal direction and how line-like the window is.
        phi = 0.5 * np.arctan2(2.0 * sxy, sxx - syy)
        tr = sxx + syy
        det = sxx * syy - sxy * sxy
        disc = np.sqrt(np.maximum(tr * tr / 4.0 - det, 0.0))
        l1 = tr / 2.0 + disc
        l2 = tr / 2.0 - disc
        line_like = (l2 < 0.02 * l1) & (l1 > 60.0)
        if line_like.sum() < Localizer.WALL_MIN_SEGMENTS:
            return None
        world = phi[line_like] + theta
        quarter = math.pi / 2.0
        dev = (world + quarter / 2.0) % quarter - quarter / 2.0
        med = float(np.median(dev))
        spread = float(np.median(np.abs(dev - med)))
        support = float(np.mean(np.abs(dev - med) < math.radians(3.0)))
        if spread > Localizer.WALL_MAX_SPREAD or support < 0.5:
            return None
        if abs(med) > Localizer.WALL_MAX_CORRECTION:
            return None
        return -med

    def update(self,
               gps: Optional[np.ndarray],
               compass: Optional[float],
               odom: Optional[np.ndarray],
               rotating: bool,
               carrying: bool = False,
               lidar: Optional[np.ndarray] = None,
               angles: Optional[np.ndarray] = None) -> None:
        if not self.initialized:
            if gps is not None:
                self.x, self.y = float(gps[0]), float(gps[1])
            if compass is not None:
                self.theta = float(compass)
            self.initialized = True
            self.steps_without_gps = 0 if gps is not None else 1
            return

        # Prediction from the odometer.
        dx = dy = 0.0
        theta_pred = self.theta
        if odom is not None and np.all(np.isfinite(odom)):
            dist, alpha, dtheta = float(odom[0]), float(odom[1]), float(odom[2])
            heading_move = self.theta + alpha
            dx = dist * math.cos(heading_move)
            dy = dist * math.sin(heading_move)
            # A carried person twists the drone a little every step, below
            # the odometer noise: while carrying, every turn is integrated.
            if rotating or carrying or abs(dtheta) > self.UNCOMMANDED_TURN:
                theta_pred = normalize_angle(self.theta + dtheta)
        x_pred = self.x + dx
        y_pred = self.y + dy

        # Heading correction from the compass, or else from the walls.
        if compass is not None:
            gain = self.COMPASS_GAIN_ROTATING if rotating else self.COMPASS_GAIN
            self.theta = normalize_angle(
                theta_pred + gain * normalize_angle(float(compass) - theta_pred))
        else:
            self.theta = theta_pred
            if lidar is not None and angles is not None:
                offset = self.wall_heading_offset(lidar, angles, self.theta)
                if offset is not None:
                    self.theta = normalize_angle(self.theta + self.WALL_GAIN * offset)

        # Position correction from the GPS.
        if gps is not None:
            ex = float(gps[0]) - x_pred
            ey = float(gps[1]) - y_pred
            gain = self.GPS_GAIN
            if self.steps_without_gps > 0 and math.hypot(ex, ey) > 40.0:
                gain = self.GPS_GAIN_RECOVER
            self.x = x_pred + gain * ex
            self.y = y_pred + gain * ey
            self.steps_without_gps = 0
        else:
            self.x = x_pred
            self.y = y_pred
            self.steps_without_gps += 1

        self.vx = 0.5 * self.vx + 0.5 * dx
        self.vy = 0.5 * self.vy + 0.5 * dy
