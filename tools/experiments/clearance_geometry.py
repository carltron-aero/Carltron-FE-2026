"""Planar footprint operations used by the optical clearance audit."""

import math


def rectangle(x0, y0, x1, y1):
    if not (x1 > x0 and y1 > y0):
        raise ValueError('Positive rectangle dimensions required')
    return [(x0,y0),(x1,y0),(x1,y1),(x0,y1)]


def transform(points, pose):
    u,v,h = pose
    if not all(math.isfinite(x) for x in (u,v,h)):
        raise ValueError('Finite pose required')
    c,s = math.cos(h),math.sin(h)
    return [(u+c*x-s*y,v+s*x+c*y) for x,y in points]


def _edges(points):
    return zip(points,points[1:]+points[:1])


def _point_segment(p, a, b):
    vx,vy = b[0]-a[0],b[1]-a[1]
    den = vx*vx+vy*vy
    if den == 0:
        return math.dist(p,a)
    t = max(0.,min(1.,((p[0]-a[0])*vx+(p[1]-a[1])*vy)/den))
    return math.hypot(p[0]-a[0]-t*vx,p[1]-a[1]-t*vy)


def signed_distance(a, b):
    """Euclidean separation, or negative SAT penetration, for convex polygons.

    Zero includes tangency. This requires convex nondegenerate input outlines.
    The negative magnitude is a translation penetration, not a contact force.
    """
    if len(a)<3 or len(b)<3:
        raise ValueError('Polygons need at least three vertices')
    separated = False
    penetration = math.inf
    for p,q in list(_edges(a))+list(_edges(b)):
        dx,dy = q[0]-p[0],q[1]-p[1]
        length = math.hypot(dx,dy)
        if length == 0:
            continue
        nx,ny = -dy/length,dx/length
        pa = [nx*x+ny*y for x,y in a]
        pb = [nx*x+ny*y for x,y in b]
        overlap = min(max(pa)-min(pb),max(pb)-min(pa))
        if overlap < 0:
            separated = True
        penetration = min(penetration,overlap)
    if not separated:
        return -max(0.,penetration)
    return min([_point_segment(p,x,y) for p in a for x,y in _edges(b)]+
               [_point_segment(p,x,y) for p in b for x,y in _edges(a)])
