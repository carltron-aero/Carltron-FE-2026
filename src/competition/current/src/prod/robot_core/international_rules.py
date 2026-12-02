"""Field rules shared by obstacle perception and navigation."""

import math


class StartButton:
    """Latch a debounced press, including a maintained ON input when requested."""

    def __init__(self, *, accept_active_at_boot=False):
        self.released = accept_active_at_boot
        self.pressed_samples = 0
        self.latched = False

    def observe(self, pressed):
        if not pressed:
            self.released = True
            self.pressed_samples = 0
        elif self.released:
            self.pressed_samples += 1
            if self.pressed_samples >= 2:
                self.latched = True
        return self.latched


class MaintainedEnable:
    """For an explicitly launched lab run with a physical enable switch."""

    def __init__(self):
        self.samples = 0
        self.accepted = False
        self.revoked = False

    def observe(self, active):
        if not active:
            self.samples = 0
            self.revoked |= self.accepted
            return False
        if self.revoked:
            return False
        if not self.accepted:
            self.samples += 1
            self.accepted = self.samples >= 2
        return self.accepted


def parking_straight_slot_reason(slot, args):
    # Startup normalizes the straight containing the bay to the bottom of the map.
    if slot.get("section") != getattr(args, "parking_section", "bottom"):
        return ""
    try:
        row = float(slot["row_m"])
        rows = sorted((float(args.obstacle_row_near_m), float(args.obstacle_row_far_m)))
    except (AttributeError, KeyError, TypeError, ValueError):
        return "parking_straight_invalid_row"
    if not math.isfinite(row):
        return "parking_straight_invalid_row"
    # WRO Q&A, 16 October: exclude all three positions nearest the outer wall.
    return "parking_straight_outer_row" if row < sum(rows) / 2 else ""


def sign_gate(slot):
    along = slot.get("x" if slot.get("section") in ("bottom", "top") else "y", slot.get("along_m", 0.0))
    return min((-1, 0, 1), key=lambda gate: abs(0.5 * gate - float(along)))


def sign_height_class(height_m, uncertainty_m):
    """Classify a floor-relative height interval, preserving ambiguous observations."""
    if not math.isfinite(height_m) or not math.isfinite(uncertainty_m) or uncertainty_m < 0:
        return None
    low, high = height_m - uncertainty_m, height_m + uncertainty_m
    for height, lower, upper in ((50, 0.025, 0.075), (100, 0.075, 0.125), (150, 0.125, 0.175)):
        if lower < low <= high < upper:
            return height
    return None


def sign_passing_color(visible_color, height_class, *, first_sign=False):
    """Return the rule color to pass, given a qualified sign classification."""
    color = str(visible_color or "").upper()
    inverse = {"RED": "GREEN", "GREEN": "RED"}
    if color not in inverse:
        return None
    if height_class == 100 or (first_sign and height_class is None):
        return color
    if height_class in (50, 150) and not first_sign:
        return inverse[color]
    return None


def sign_for_navigation(slot, height_class, require_height):
    if height_class is None and not require_height:
        return slot

    def convert(color):
        return sign_passing_color(color, height_class) or ""

    projected = dict(slot, sign_height_mm=height_class, height_pending=height_class is None)
    for key in ("color", "known_color", "current_color", "proposed_color", "raw_color"):
        if key in slot:
            projected[key] = convert(slot[key])
    if slot.get("color_debug"):
        projected["color_debug"] = dict(slot["color_debug"], proposed_color=convert(slot["color_debug"].get("proposed_color")))
    # These camera events may still commit independently of the current color.
    # When height is qualified, the planner handles them in passing-color space.
    projected["color_measurements"] = [
        {key: convert(value) if key in ("label", "color", "proposed_color") else value
         for key, value in event.items()}
        for event in slot.get("color_measurements", []) if isinstance(event, dict)
    ] if height_class is not None else []
    return projected
