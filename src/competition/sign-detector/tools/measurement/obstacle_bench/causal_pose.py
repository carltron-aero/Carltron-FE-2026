"""Register recorded sensor data with the onboard poses available at receipt."""

from bisect import bisect_right
import math

import numpy as np


class CausalPose:
    # Allow normal log jitter, but do not interpolate across a missing trace.
    max_gap_s = .080
    max_hold_s = .030

    def __init__(self, rows, invalid=(), *, ordered=False):
        samples = np.asarray(rows if ordered else sorted(rows), dtype=float).reshape(-1, 5)
        if not ordered:
            _, distinct = np.unique(samples[:, 0], return_index=True)
            samples = samples[distinct]
        self.stamps = samples[:, 0]
        self.ready = samples[:, 1]
        self.values = samples[:, 2:5].copy()
        self.values[:, 2] = np.unwrap(self.values[:, 2])
        self.last_ready = np.maximum.accumulate(self.ready)
        self.invalid = np.asarray(invalid, dtype=float)

    def at_many(self, stamps, available_s):
        stamps = np.asarray(stamps)
        # Limit the search to the part of the trace near the requested times.
        first = max(0, np.searchsorted(self.stamps, stamps.min()-self.max_gap_s)-1)
        end = np.searchsorted(self.last_ready, available_s, side="right")
        last = np.searchsorted(self.stamps, stamps.max()+self.max_gap_s, side="right")
        candidates = np.arange(first, min(end, last))
        if end < last:
            # A slightly delayed row can appear before another ready pose.
            tail = np.arange(max(first, end), last)
            candidates = np.r_[candidates, tail[self.ready[tail] <= available_s]]
        if not len(candidates):
            return np.full((len(stamps), 3), np.nan)
        times = self.stamps[candidates]
        previous = np.searchsorted(times, stamps, side="right")-1
        a = np.maximum(previous, 0)
        b = np.minimum(a+1, len(times)-1)
        gap = times[b]-times[a]
        age = stamps-times[a]
        interpolate = (previous >= 0) & (gap > 0) & (gap <= self.max_gap_s)
        invalid = self.invalid[:np.searchsorted(self.invalid, available_s, side="right")]
        blocked = np.zeros(len(stamps), dtype=bool)
        if len(invalid):
            previous_break = np.searchsorted(invalid, times[a], side="right")
            blocked = np.searchsorted(invalid, stamps, side="right") > previous_break
            interpolate &= np.searchsorted(invalid, times[b], side="right") == previous_break
        w = np.divide(age, gap, out=np.zeros_like(age), where=interpolate)
        values = self.values[candidates]
        result = values[a]+w[:, None]*(values[b]-values[a])
        usable = (previous >= 0) & (stamps <= available_s) & ~blocked & (interpolate | (age <= self.max_hold_s))
        result[~usable] = np.nan
        return result

    def at(self, stamp, available_s):
        if stamp > available_s:
            return None
        next_index = bisect_right(self.stamps, stamp)
        previous = next_index-1
        while previous >= 0 and self.ready[previous] > available_s:
            previous -= 1
        if previous < 0:
            return None
        earlier = self.stamps[previous]
        age = stamp-earlier
        if age > self.max_gap_s:
            return None
        invalid_end = bisect_right(self.invalid, available_s)
        invalid_link = bisect_right(self.invalid, earlier, hi=invalid_end)
        if invalid_link < invalid_end and self.invalid[invalid_link] <= stamp:
            return None
        while next_index < len(self.stamps) and self.ready[next_index] > available_s:
            next_index += 1
        value = self.values[previous]
        if next_index < len(self.stamps):
            later = self.stamps[next_index]
            if later-earlier <= self.max_gap_s and (invalid_link == invalid_end or self.invalid[invalid_link] > later):
                value = value+age/(later-earlier)*(self.values[next_index]-value)
                return (value[:2], float(value[2])) if np.isfinite(value[0]) else None
        return (value[:2].copy(), float(value[2])) if age <= self.max_hold_s and np.isfinite(value[0]) else None


class LiveCausalPose(CausalPose):
    """Append an ordered pose stream without rebuilding its whole window on each delivery."""

    def __init__(self, limit):
        self.stamps = []
        self.ready = []
        self.values = []
        self.invalid = []
        self.limit = limit
        self.previous_yaw = None
        self.yaw_offset = 0.

    def extend(self, entries, invalid):
        for stamp, ready, x, y, yaw in entries:
            if self.previous_yaw is not None:
                jump = yaw-self.previous_yaw
                if jump > math.pi:
                    self.yaw_offset -= math.tau
                elif jump < -math.pi:
                    self.yaw_offset += math.tau
            self.previous_yaw = yaw
            self.stamps.append(stamp)
            self.ready.append(ready)
            self.values.append(np.array((x, y, yaw+self.yaw_offset)))
        self.invalid.extend(invalid)
        for queue in (self.stamps, self.ready, self.values, self.invalid):
            del queue[:-self.limit]

    def at_many(self, stamps, available_s):
        rows = [(t, ready, *value) for t, ready, value in zip(self.stamps, self.ready, self.values)]
        return CausalPose(rows, self.invalid, ordered=True).at_many(stamps, available_s)
