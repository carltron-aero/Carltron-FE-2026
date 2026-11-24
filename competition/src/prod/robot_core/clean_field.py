"""Onboard start check for the supervised clean field comparison."""

import math


class BayStartCheck:
    def __init__(self):
        self.since = None
        self.previous = None
        self.ready = False

    def observe(self, pose, now):
        if self.ready:
            return True
        eligible = (pose is not None and 0 <= now - pose.t <= .040
                    and .165 <= pose.x <= .285 and -1.430 <= pose.y <= -1.335
                    and abs(pose.h) <= 12 and math.hypot(pose.vx, pose.vy) <= .03
                    and abs(pose.vh) <= 3.)
        if not eligible:
            self.since = None
            self.previous = None
            return False
        if self.previous is None or not 0 <= pose.t - self.previous <= .080:
            self.since = pose.t
        self.previous = pose.t
        self.ready = pose.t - self.since >= .25
        return self.ready
