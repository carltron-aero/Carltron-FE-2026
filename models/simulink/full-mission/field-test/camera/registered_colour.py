"""Check a colour sample against the projected lower face of its LiDAR slot."""

import numpy as np

from sign_height_observation import near_face, projected_columns, sample_colours


def lower_face_colour(rgb, calibration, xy, field_yaw):
    distance = float(np.linalg.norm(xy))
    if not .10 < distance <= .85:
        return "OTHER"
    bearing = np.arctan2(xy[1], xy[0])
    angles = bearing + np.linspace(-.45, .45, 7) * np.arctan2(.025, distance)
    directions = np.column_stack((np.cos(angles), np.sin(angles)))
    horizontal = directions * near_face(directions, xy, field_yaw)[:, None]
    # All regulation pillar heights include these parts of the lower face.
    pixels = projected_columns(horizontal, np.array([.012, .023, .034]), calibration)
    colours, valid = sample_colours(rgb, pixels, calibration["image_support"])
    coloured = (colours >= .15) & valid[..., None]
    red, green = np.count_nonzero(np.count_nonzero(coloured, axis=0) >= 2, axis=0)
    if red >= 4 and green <= 1:
        return "RED"
    if green >= 4 and red <= 1:
        return "GREEN"
    return "OTHER"
