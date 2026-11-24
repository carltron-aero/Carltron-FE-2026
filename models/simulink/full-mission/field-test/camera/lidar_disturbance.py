"""Virtual wall displacement and bearing-dependent range error."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class LidarDisturbance:
    right_wall_delta_m: float = 0.
    range_ripple_m: float = 0.
    wall_match_m: float = .055

    def __post_init__(self):
        for name, low, high in (
            ("right_wall_delta_m", -.12, .12), ("range_ripple_m", 0., .045), ("wall_match_m", .01, .15),
        ):
            value = getattr(self, name)
            if not math.isfinite(value) or not low <= value <= high:
                raise ValueError(f"{name} must be between {low} and {high}")

    def apply(self, origin, world_angles, sensor_angles, raw):
        """Shift only returns associated with the original right wall.

        The shift preserves existing fit residuals along each ray. Closer
        returns are preserved by the wall association gate. The range
        ripple is a separate distortion of every positive finite return.
        """
        raw = np.asarray(raw)
        output = raw.copy()
        origin = np.broadcast_to(origin, (len(raw), 2))
        valid = np.isfinite(raw) & (raw > .06)
        wall = np.zeros_like(valid)
        if self.right_wall_delta_m:
            dx = np.cos(world_angles)
            dy = np.sin(world_angles)
            with np.errstate(divide="ignore", invalid="ignore"):
                expected = (1.5-origin[:, 0])/dx
                intersection_y = origin[:, 1]+expected*dy
                change = self.right_wall_delta_m/dx
            wall = (valid & (dx > .25) & (expected > .06)
                    & (np.abs(intersection_y) <= 1.45)
                    & (np.abs(raw-expected) <= self.wall_match_m)
                    & (raw+change > .06))
            output[wall] += change[wall]
        if self.range_ripple_m:
            output[valid] = np.maximum(.061, output[valid]+self.range_ripple_m*np.sin(2.*sensor_angles[valid]))
        return output, wall
