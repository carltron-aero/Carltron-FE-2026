"""Use the visible background of a nominated 50 mm sign seat."""

import numpy as np

from replay_perception_policy import SWEEP_OFFSETS, sample_colour_patch, stripe_colour
from sign_height_observation import colour_scores
from survey_floor_contrast import green_sign_strength


HEIGHTS = np.linspace(.022, .048, 8)
FLANKS = SWEEP_OFFSETS <= -.075, SWEEP_OFFSETS >= .075
VOLUME = tuple(abs(SWEEP_OFFSETS-offset) <= .016 for offset in (-.036, -.018, 0., .018, .036))


def background_support(sampled, valid, *, allow_lower_band=False):
    """Return conflicting colour, insufficient, partial or full background support."""
    footprint = abs(SWEEP_OFFSETS) <= .060
    if not valid[:, footprint].all():
        return 0
    if stripe_colour(sampled, valid) is not None:
        return -1

    colours = sampled.astype(float)
    references = np.stack([np.median(colours[:, flank], axis=1) for flank in FLANKS])
    flank_visible = np.stack([valid[:, flank].all(axis=1) for flank in FLANKS])
    light = references.mean(axis=2)
    usable = flank_visible & (light >= 80) & (light <= 240) & (np.ptp(references, axis=2) <= .34*light)
    residual = abs(colours[None]-references[:, :, None])/np.maximum(35., references[:, :, None])
    matches = (residual.max(axis=3) <= .22) & usable[:, :, None]
    light = colours.mean(axis=2)
    red = colour_scores(sampled)[:, :, 0]
    green = green_sign_strength(sampled)[0]
    background = matches.any(axis=0) & (light >= 65) & (colours.max(axis=2) <= 247) & (red <= .16) & (green <= .10)
    # Each plausible horizontal placement needs background inside its face.
    # A bright flank outside the face cannot clear that placement.
    weakest = min(float(background[:, patch].mean()) for patch in VOLUME)
    if weakest >= .90:
        return 2
    if weakest >= .50:
        return 1
    # At a shallow viewing angle the upper rows can project onto the dark
    # horizon. Use the illuminated lower half only as partial support, which
    # still requires fresh through-rays from the depth camera.
    if allow_lower_band and all(background[:4, patch].mean() >= .90 for patch in VOLUME):
        return 1
    return 0


def seat_background_vote(run, pose, index, goal):
    sample = sample_colour_patch(run, pose, index, goal, native=True, sweep=True, fast=True,
                                 heights=HEIGHTS, minimum_range_m=.36, check_width_occlusion=True)
    return background_support(*sample, allow_lower_band=True) if sample is not None else 0
