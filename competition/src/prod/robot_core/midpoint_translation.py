"""Bounded, independently confirmed field translation from timestamped scan fits."""

from collections import deque
import math


class MidpointTranslation:
    blend_s = 0.055
    unconfirmed_m = 0.002
    confirmed_m = 0.005
    max_agreement_age_s = 0.15
    agreement_m = 0.009
    gain = 0.80

    def __init__(self):
        self.reset()

    def reset(self):
        self.start = self.target = (0.0, 0.0)
        self.available_t = 0.0
        self.scan_t = 0.0
        self.history = deque(maxlen=2)

    def at(self, now):
        if self.start == self.target or now >= self.available_t + self.blend_s:
            return self.target
        fraction = max(0.0, (now - self.available_t) / self.blend_s)
        return tuple(a + fraction * (b - a) for a, b in zip(self.start, self.target))

    def hold(self, now):
        self.start = self.target = self.at(now)
        self.available_t = now
        self.history.clear()

    def observe(self, scan_t, now, observed, authorities=(1.0, 1.0)):
        if not self.scan_t < scan_t <= now or not all(math.isfinite(t) for t in (scan_t, now)):
            return None
        observed = tuple(value if value is not None and math.isfinite(value) else None for value in observed)
        if all(value is None for value in observed):
            return None
        current = self.at(now)
        steps, confirmed, targets = [], [], []
        for axis, value in enumerate(observed):
            if value is None:
                steps.append(0.0)
                confirmed.append(False)
                targets.append(self.target[axis])
                continue
            residual = value - current[axis]
            sign = math.copysign(1.0, residual)
            supported = any(
                0.0 < scan_t - stamp <= self.max_agreement_age_s
                and earlier[axis] is not None
                and abs(earlier[axis] - value) <= self.agreement_m
                and (earlier[axis] - current[axis]) * sign >= 0.001
                for stamp, earlier in self.history
            )
            cap = self.confirmed_m if supported else self.unconfirmed_m
            authority = max(0.0, min(1.0, authorities[axis]))
            step = max(-cap, min(cap, authority * self.gain * residual))
            steps.append(step)
            confirmed.append(supported)
            targets.append(current[axis] + step)
        self.history.append((scan_t, observed))
        self.scan_t = scan_t
        self.start, self.target, self.available_t = current, tuple(targets), now
        return tuple(steps), tuple(confirmed)
