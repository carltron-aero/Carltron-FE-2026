"""Batched LiDAR plane clearance for the same 50 mm slots and evidence rules."""

import numpy as np


def clear_slots(rays, goals):
    origins, directions, distances = rays
    delta_x = goals[:,0,None]-origins[:,0]
    delta_y = goals[:,1,None]-origins[:,1]
    across = delta_x*directions[:,1]-delta_y*directions[:,0]
    possible = abs(across) <= .025*(abs(directions[:,0])+abs(directions[:,1]))+1e-10
    slots, beams = np.nonzero(possible)
    delta = goals[slots]-origins[beams]
    direction = directions[beams]
    actual = distances[beams]
    with np.errstate(divide='ignore', invalid='ignore'):
        lower, upper = (delta-.025)/direction, (delta+.025)/direction
    parallel = abs(direction) < 1e-10
    near_axis = np.where(parallel, -np.inf, np.minimum(lower, upper))
    far_axis = np.where(parallel, np.inf, np.maximum(lower, upper))
    near = np.maximum(near_axis[:,0], near_axis[:,1])
    far = np.minimum(far_axis[:,0], far_axis[:,1])
    intersects = (near > 0) & (far > near) & ~(parallel & (abs(delta) > .025)).any(axis=1)
    hits = (actual >= near-.030) & (actual <= far+.030)
    blocked = actual < near-.040
    clear = np.bincount(slots[intersects & (actual > far+.075)], minlength=len(goals))
    occupied = np.bincount(slots[intersects & (hits | blocked)], minlength=len(goals))
    return (clear >= 2) & (occupied == 0)
