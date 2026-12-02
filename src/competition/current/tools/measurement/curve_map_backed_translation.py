"""Numeric qualification of sustained gyro/LiDAR translation fallback.

No devices or control authority. Map timestamps are acquisition/receipt source
times, not the completion times of delayed fitting work. Existing fit gates
remain responsible for residual, normal-direction and information checks.
"""
from collections import deque
import math


def qualified_map_fit(row):
    try:
        eigen=row['information_eigenvalues']
        return (row.get('accepted') is True and len(eigen)==3
            and all(math.isfinite(float(x)) and x>=.01 for x in eigen)
            and row['points']>=40 and row['walls']>=2
            and 0<=row['median_residual_mm']<18 and 0<=row['p80_residual_mm']<35)
    except (KeyError,TypeError,ValueError):return False


class MapSupport:
    def __init__(self):self.rows=deque(maxlen=16)

    def observe(self,source,available,quality):
        if not qualified_map_fit(quality):return
        if not all(math.isfinite(v) for v in (source,available)) or source>available:return
        if self.rows and source<=self.rows[-1]['source_s']:return
        self.rows.append(dict(source_s=source,available_s=available,
            minimum_information_eigenvalue=min(quality['information_eigenvalues']),
            median_residual_mm=quality['median_residual_mm'],p80_residual_mm=quality['p80_residual_mm']))

    def snapshot(self):return [dict(row) for row in self.rows]


def map_backed_health(now,last_map,xy_sigma_m,support,*,received_age_limit=.12):
    if not math.isfinite(now):return 'otos_translation_bridge_map_stale'
    if last_map is None or not math.isfinite(last_map) or not 0<=now-last_map<=received_age_limit:
        return 'otos_translation_bridge_map_stale'
    if xy_sigma_m is None or not math.isfinite(xy_sigma_m) or not 0<=xy_sigma_m<=.08:
        return 'otos_translation_bridge_covariance'
    try:
        recent={float(r['source_s']) for r in support
                if math.isfinite(r['source_s']) and math.isfinite(r['available_s'])
                and r['source_s']<=r['available_s']<=now and 0<=now-r['source_s']<=.18+received_age_limit}
    except (KeyError,TypeError,ValueError):return 'otos_translation_bridge_map_support'
    if len(recent)<3:return 'otos_translation_bridge_map_support'
    # A legacy accepted-but-geometrically-unqualified fit cannot refresh this
    # support window while last_map silently refers to a newer, different fit.
    if last_map not in recent:return 'otos_translation_bridge_map_geometry'
    return None
