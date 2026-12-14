"""An RGB-only controller. No Isaac Sim or ground-truth dependencies."""

from dataclasses import dataclass

import numpy as np

IMAGE_WIDTH = 320
IMAGE_HEIGHT = 180
STOP_ROW = 148
RED_SLOW_ROW = 75
WHEEL_LIMIT = 12.0
MAX_DOCK_STRIPE_SLOPE = 0.035


@dataclass(frozen=True)
class Observation:
    line_x: float | None
    red_row: int | None
    red_slope: float | None = None


class LineFollower:
    def __init__(self, *, check_dock_stripe=False):
        self.dock_latched = False
        self.stop_frames = 0
        self.check_dock_stripe = check_dock_stripe

    def observe(self, rgb):
        # Look near the robot for lateral centering, leaving the top of the image out.
        roi = rgb[105:158, 12:308].astype(np.int16)
        dark = np.max(roi, axis=2) < 72
        row_counts = dark.sum(axis=1)
        # Reject tiny specks, shadows crossing most of the frame and the stop stripe.
        usable = (row_counts >= 7) & (row_counts <= 105)
        rows, columns = np.where(dark & usable[:, None])
        line_x = float(np.median(columns) + 12) if len(rows) >= 100 and usable.sum() >= 10 else None

        rgb_red = rgb[37:172, 28:292].astype(np.int16)
        r, g, b = np.moveaxis(rgb_red, 2, 0)
        red = (r > 95) & (r - g > 52) & (r - b > 45)
        red_rows = np.flatnonzero(red.sum(axis=1) > 110)
        red_row = int(np.median(red_rows)) + 37 if len(red_rows) >= 3 else None
        red_slope = None
        if self.check_dock_stripe and red_row is not None:
            ys, xs = np.nonzero(red)
            columns = np.unique(xs)
            if len(columns) >= 110:
                centers = [np.median(ys[xs == column]) for column in columns]
                red_slope = float(np.polyfit(columns, centers, 1)[0])
        return Observation(line_x, red_row, red_slope)

    def command(self, observation):
        red_row = observation.red_row
        if red_row is not None and red_row >= STOP_ROW:
            if self.check_dock_stripe and (observation.red_slope is None
                    or abs(observation.red_slope) > MAX_DOCK_STRIPE_SLOPE):
                self.stop_frames = 0
                return 0.0, 0.0, "dock_skew_stop"
            self.stop_frames += 1
            if self.stop_frames >= 2:
                self.dock_latched = True
            return 0.0, 0.0, "docked" if self.dock_latched else "confirm_stop"
        self.stop_frames = 0
        if self.dock_latched:
            return 0.0, 0.0, "docked"
        if observation.line_x is None:
            return 0.0, 0.0, "line_lost"
        error = (observation.line_x - (IMAGE_WIDTH - 1) / 2) / (IMAGE_WIDTH / 2)
        angular = float(np.clip(-1.85 * error, -1.25, 1.25))
        forward = 0.18 / (1.0 + 0.85 * abs(angular))
        if red_row is not None and red_row >= RED_SLOW_ROW:
            return float(np.interp(red_row, [RED_SLOW_ROW, STOP_ROW], [0.13, 0.032])), angular, "approach"
        return forward, angular, "follow"
