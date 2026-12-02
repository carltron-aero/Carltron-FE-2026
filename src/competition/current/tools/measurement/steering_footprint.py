"""Oriented body and protected-island clearance for the 3 m test field."""

import math


def wall_and_island_clearance(x, y, heading):
    """Outer wall gap and a separating-axis lower bound for the protected island."""
    c, s = math.cos(heading), math.sin(heading)
    mx, my = x+.023*c, y+.023*s
    ex, ey = .177*abs(c)+.069*abs(s), .177*abs(s)+.069*abs(c)
    dx, dy = mx-1.5, my-1.5
    island_radius = .5*(abs(c)+abs(s))
    island = max(abs(dx)-.5-ex,abs(dy)-.5-ey,
                 abs(dx*c+dy*s)-island_radius-.177,abs(dy*c-dx*s)-island_radius-.069)
    return min(mx-ex,3-mx-ex,my-ey,3-my-ey), island
