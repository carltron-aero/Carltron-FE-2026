"""Bounded read-time uncertainty for the OTOS consistency check; no devices.

The source does not expose its acquisition clock. A read bracket is a limited
uncertainty allowance, not a calibrated timestamp correction. Large/reversed
increments and the independent rolling/external checks remain separate.
"""
import math


def attach_read_bracket(sample, burst):
    if not burst:
        return
    before, after = burst.get('before_ns'), burst.get('after_ns')
    if isinstance(before, int) and isinstance(after, int) and 0 <= before <= after:
        sample.read_started_s = before / 1e9
        sample.read_completed_s = after / 1e9


def increment_consistency(previous, sample, timing_aware=False):
    dt = sample.t - previous.t
    dx, dy = sample.x - previous.x, sample.y - previous.y
    vx, vy = (sample.vx + previous.vx) / 2, (sample.vy + previous.vy) / 2
    raw = math.hypot(dx - vx * dt, dy - vy * dt)
    result = dict(raw_residual_m=raw, residual_m=raw, timing_allowance_used=False)
    if not timing_aware:
        return result
    brackets = []
    for row in (previous, sample):
        lo, hi = getattr(row, 'read_started_s', None), getattr(row, 'read_completed_s', None)
        if lo is None or hi is None or not all(math.isfinite(v) for v in (lo, hi, row.t)):
            return result
        # A stalled/very old transaction must not excuse an arbitrary motion.
        if not 0 <= hi-lo <= .015 or not -.0001 <= row.t-hi <= .005:
            return result
        brackets.append((lo, hi))
    (a, b), (c, d) = brackets
    if c < a or d < b:
        return result
    lower, upper = max(0., c-b), d-a
    if upper < lower:
        return result
    vv = vx*vx + vy*vy
    best = max(lower, min(upper, (dx*vx+dy*vy)/vv if vv else lower))
    residual = math.hypot(dx-vx*best, dy-vy*best)
    # Never make a case less consistent than the existing endpoint check.
    result.update(residual_m=min(raw, residual), timing_allowance_used=True,
        read_interval_s=[lower, upper], best_interval_s=best)
    return result
