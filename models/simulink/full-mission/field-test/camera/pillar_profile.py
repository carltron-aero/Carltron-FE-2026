"""Deterministic camera appearance and detector-only LiDAR return profiles."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class PillarProfile:
    brightness: float = 1.
    chroma: float = 1.
    glare: float = 0.
    rgb: tuple | None = None
    max_returns: int | None = None
    range_bias_m: float = 0.
    range_noise_m: float = 0.
    seed: int = 0
    width_m: float = .05
    depth_m: float = .05
    height_m: float = .10
    offset_x_m: float = 0.
    offset_y_m: float = 0.
    ambient_gain: float = 1.
    return_period_scans: int = 1
    active_scans: int = 1

    def __post_init__(self):
        for name, low, high in (
            ("brightness", 0., 2.), ("chroma", 0., 1.), ("glare", 0., 1.),
            ("range_bias_m", -.05, .05), ("range_noise_m", 0., .05),
            ("width_m", .015, .15), ("depth_m", .015, .15), ("height_m", .025, .20),
            ("offset_x_m", -.15, .15), ("offset_y_m", -.15, .15), ("ambient_gain", .15, 2.),
        ):
            value = getattr(self, name)
            if not math.isfinite(value) or not low <= value <= high:
                raise ValueError(f"{name} must be between {low} and {high}")
        if self.rgb is not None and (len(self.rgb) != 3 or not all(
                type(v) is int and 0 <= v <= 255 for v in self.rgb)):
            raise ValueError("rgb must contain three 8-bit integers")
        if self.max_returns is not None and (
                type(self.max_returns) is not int or not 0 <= self.max_returns <= 10000):
            raise ValueError("max_returns must be null or a nonnegative integer")
        # MATLAB writes sufficiently large JSON numbers in scientific
        # notation, even if the recipe contains an exact integer.
        seed = self.seed
        if type(seed) not in (int, float) or not 0 <= seed < 2**32 or seed != int(seed):
            raise ValueError("seed must be an unsigned 32-bit integer")
        object.__setattr__(self, "seed", int(seed))
        if (type(self.return_period_scans) is not int or type(self.active_scans) is not int
                or not 1 <= self.active_scans <= self.return_period_scans <= 100):
            raise ValueError("Sweep visibility requires 1 <= active_scans <= return_period_scans <= 100.")

    def geometry(self, item):
        return dict(item, x=item["x"]+self.offset_x_m, y=item["y"]+self.offset_y_m,
                    width_m=self.width_m, depth_m=self.depth_m, height_m=self.height_m)

    def expose(self, rgb):
        if self.ambient_gain == 1.:
            return rgb
        return np.clip(np.rint(rgb*self.ambient_gain), 0, 255).astype(np.uint8)

    def colour(self, nominal, position, light=1.):
        """Return RGB in the sample domain; position is fractional pillar width."""
        base = np.asarray(nominal if self.rgb is None else self.rgb, dtype=float)
        luminance = base @ np.array([.299, .587, .114])
        tint = light*self.brightness*(luminance+self.chroma*(base-luminance))
        if self.glare:
            stripe = self.glare*np.exp(-.5*((np.asarray(position)-.62)/.13)**2)
            tint = tint+(255.-tint)*stripe[..., None]
        return np.clip(tint, 0., 255.)

    def returns(self, physical, synthetic, eligible, capture, minimum=0., maximum=np.inf):
        """Retain nearer physical hits and leave missed beams at their physical value."""
        if capture % self.return_period_scans >= self.active_scans:
            return physical.copy(), np.zeros_like(eligible, dtype=bool)
        candidate = np.where(eligible)[0]
        altered = np.asarray(synthetic, dtype=float).copy()
        if len(candidate):
            rng = np.random.default_rng(np.random.SeedSequence([self.seed, int(capture)]))
            altered[candidate] += self.range_bias_m
            if self.range_noise_m:
                altered[candidate] += self.range_noise_m*rng.standard_normal(len(candidate))
        valid = (eligible & np.isfinite(altered) & (altered > 0.)
                 & (altered >= minimum) & (altered <= maximum)
                 & (~np.isfinite(physical) | (physical <= 0.) | (altered < physical)))
        if self.max_returns is not None and np.count_nonzero(valid) > self.max_returns:
            candidates = np.flatnonzero(valid)
            retained = rng.permutation(candidates)[:self.max_returns]
            valid[:] = False
            valid[retained] = True
        return np.where(valid, altered, physical), valid
