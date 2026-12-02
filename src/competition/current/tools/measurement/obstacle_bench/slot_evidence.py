"""Confirm independent, recent observations without filling missing data."""

from collections import Counter
import math

import numpy as np


LIDAR_HISTORY_S = .55
DEPTH_HISTORY_S = .56
RGB_HISTORY_S = .72
CLASSES = {"short": 50, "standard": 100, "tall": 150}


def lidar_roi(points, goal):
    """Replay the 90 mm slot ROI and production point/compactness defaults."""
    chosen = points[np.linalg.norm(points-goal, axis=1) <= .09]
    count = len(chosen)
    rms = float(np.sqrt(np.mean(np.sum((chosen-chosen.mean(axis=0))**2, axis=1)))) if count else None
    return dict(hits=count, rms_mm=None if rms is None else round(rms*1000, 1),
                supported=count >= 10 or (count >= 4 and rms <= .045))


def presence_and_height(observations, lidar_supported, now):
    plausible = [(stamp, item) for stamp, item in observations
                 if item.get("presence") == "supported"]
    depth_present = len(plausible) >= 2 and now-plausible[-1][0] <= .22
    resolved = [(stamp, item) for stamp, item in plausible if item.get("height_class")]
    votes = Counter(item["height_class"] for _, item in resolved)
    if not votes:
        return dict(depth_presence=depth_present, observations=len(plausible))
    height, count = votes.most_common(1)[0]
    support = [stamp for stamp, item in resolved if item["height_class"] == height]
    top = [item["top_mm"] for _, item in plausible if "top_mm" in item and item.get("upper_returns", 0) == 0]
    consistent = sum(abs(value-CLASSES[height]) <= 22 for value in top)
    # Each entry comes from a distinct native capture. A lone clean edge can
    # suggest a height. Repeated clean edges and nearby estimates qualify it.
    confirmed = (count >= 2 and support[-1]-support[0] >= .034 and now-support[-1] <= .22
                 and consistent >= 3 and consistent >= math.ceil(.65*len(top)) and count == len(resolved)
                 and (lidar_supported or len(plausible) >= 4))
    evidence = dict(depth_presence=depth_present, observations=len(plausible),
                    height_class=height if confirmed else None, height_candidate=height, height_support=count,
                    top_consistent=consistent, last_height_s=support[-1] if confirmed else None)
    return check_scan_plane(evidence, lidar_supported)


def check_scan_plane(evidence, lidar_supported):
    # The scan plane crosses the 100 and 150 mm signs on this chassis. If
    # it sees the slot repeatedly, keep a partial 50 mm depth shape unresolved.
    if lidar_supported and evidence.get("height_class") == "short":
        return dict(evidence, height_class=None, last_height_s=None, height_conflict="lidar_plane")
    return evidence


def colour_confirmation(observations, presence, now):
    matched = [(stamp, item["colour"]) for stamp, item in observations if item.get("colour")]
    if not matched:
        return dict(colour=None, colour_support=0)
    counts = Counter(colour for _, colour in matched)
    colour, _ = counts.most_common(1)[0]
    times = [stamp for stamp, label in matched if label == colour]
    for end in range(len(times)-1, 1, -1):
        last = times[end]
        age = now-last
        if last-times[end-2] <= .27 and presence and len(counts) == 1 and age <= .54:
            support = sum(0 <= last-time <= .27 for time in times)
            return dict(colour=colour, colour_support=support,
                        colour_state="fresh" if age <= .13 else "retained", colour_age_ms=round(age*1000))
    return dict(colour=None, colour_candidate=colour, colour_support=len(times))
