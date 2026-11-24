"""Experimental planner modification for the closed-loop mission bench."""

from contextlib import ExitStack, contextmanager
import inspect
import math


# The chassis nose and pillar envelope use the existing Simulink guard dimensions.
# The combined 27 mm allowance covers range error and desired separation.
RETURN_RESERVE_M = .1968 + .027
CENTRE_RESERVE_M = RETURN_RESERVE_M + math.sqrt(2.) * .025
REACTION_S = .25
BRAKE_MPS2 = 1.
SPEED_LIMIT_MPS = .13
MIN_REQUEST_MPS = .035
MAX_SCAN_AGE_S = .15


def recent_colour(obstacle, clock):
    return any(
        sample.get("label") in ("RED", "GREEN")
        and sample.get("real_measurement")
        and sample.get("confidence", 0.) >= .5
        and 0. <= clock - sample.get("result_t", -math.inf) <= .50
        for sample in obstacle.get("color_measurements", ())
    )


def approach_speed(clearance_m, speed_mps):
    """Return a forward cap when there is enough distance to stop."""
    if not all(math.isfinite(value) for value in (clearance_m, speed_mps)):
        return None
    if clearance_m <= 0. or speed_mps < -.015:
        return None
    q = REACTION_S * BRAKE_MPS2
    cap = math.sqrt(q * q + 2. * BRAKE_MPS2 * clearance_m) - q
    request = min(SPEED_LIMIT_MPS, .8 * cap)
    if request < MIN_REQUEST_MPS or speed_mps > cap:
        return None
    return request


def qualified_approach(route, obstacle, pose, mode, trigger, now, scan, observed_range):
    if mode != "unknown" or trigger == "post_unpark_start_section":
        return None
    if not obstacle.get("current") or obstacle["section"] != route.section:
        return None
    if route.primitive != route.section + "_straight" or abs(route.heading_error_deg) > 25.:
        return None
    if scan is None or not 0. <= now - scan[1] <= MAX_SCAN_AGE_S:
        return None
    if not math.isfinite(observed_range) or observed_range <= 0.:
        return None
    # Start the original stationary confirmation as soon as a recent colour
    # arrives. That confirmation still owns the vote window and commitment.
    if recent_colour(obstacle, now + 100.):
        return None
    heading = math.radians(pose.h)
    forward_speed = pose.vx * math.cos(heading) + pose.vy * math.sin(heading)
    # The map delta is to the slot centre, while the scanner statistic comes
    # from the visible surface. Enforce both bounds in their own reference.
    clearance = min(observed_range - RETURN_RESERVE_M,
                    obstacle["delta_m"] - CENTRE_RESERVE_M)
    cap = approach_speed(clearance, forward_speed)
    if cap is None:
        return None
    return dict(slot_id=obstacle["id"], cap_mps=cap, remaining_m=clearance)


def instrument(function, replacements):
    source = inspect.getsource(function)
    for old, new in replacements:
        if source.count(old) != 1:
            raise RuntimeError(f"Planner candidate anchor changed in {function.__name__}.")
        source = source.replace(old, new)
    local = {}
    code = compile(source, "sightline_candidate:" + function.__name__, "exec")
    exec(code, function.__globals__, local)
    return local[function.__name__]


@contextmanager
def sightline_candidate(navigation, bridge):
    """Patch the archived planner during one native scenario and restore it."""
    from unittest.mock import patch

    def assess(route, obstacle, pose, mode, trigger, clock):
        if trigger == "sightline_late_evidence":
            bridge.sightline_rearms[obstacle["id"]] = round(clock - 100., 3)
            return None
        result = qualified_approach(route, obstacle, pose, mode, trigger,
                                    clock - 100., bridge.sensor_course.range.scan, bridge.sign_range)
        if result is not None:
            bridge.sightline_checks.append([round(clock - 100., 3), result])
        return result

    def rearm(route, obstacle, pose, clock):
        if not bridge.config.get("sightlineRearm") or obstacle["id"] in bridge.sightline_rearms:
            return False
        scan = bridge.sensor_course.range.scan
        return (
            bool(obstacle.get("current")) and obstacle["section"] == route.section
            and route.primitive == route.section + "_straight" and abs(route.heading_error_deg) <= 25.
            and .12 <= obstacle["delta_m"] <= .55 and math.hypot(pose.vx, pose.vy) <= .025
            and scan is not None and 0. <= clock - 100. - scan[1] <= MAX_SCAN_AGE_S
            and recent_colour(obstacle, clock)
        )

    select = "    _priority, delta, obs, mode, trigger_source, deadline_status, deadline_bypass_used = min(candidates, key=lambda item: (item[0], item[1]))"
    speed = '    obstacle_mode_max_speed_mps = None'
    limit = "        if hold_limit_reached and not deadline_bypass_used:\n            continue"
    candidate = "                distance_source = \"distance_unknown\""
    with ExitStack() as stack:
        stack.enter_context(patch.object(navigation, "_matrix_sightline_approach", assess, create=True))
        stack.enter_context(patch.object(navigation, "_matrix_sightline_rearm", rearm, create=True))
        hold = instrument(navigation._color_confirmation_hold, (
            (limit, """        evidence_rearm = False
        if hold_limit_reached and not deadline_bypass_used:
            evidence_rearm = needs_unknown and _matrix_sightline_rearm(route, obs, pose, now)
            if not evidence_rearm:
                continue"""),
            (candidate, '                distance_source = "sightline_late_evidence" if evidence_rearm else "distance_unknown"'),
            (select, select + """
    sightline = _matrix_sightline_approach(route, obs, pose, mode, trigger_source, now)
    if sightline is not None:
        return False, "", "", 0., False, False, {"sightline_approach": sightline,
            "post_unpark_start_confirmation": post_unpark_status}
"""),
        ))
        plan = instrument(navigation.build_navigation_debug, ((speed, """
    sightline = color_confirmation_status.get("sightline_approach")
    if sightline is not None and speed_cap > 0.:
        speed_cap = min(speed_cap, sightline["cap_mps"])
        speed_reason = "sightline_approach"
""" + speed),))
        stack.enter_context(patch.object(navigation, "_color_confirmation_hold", hold))
        stack.enter_context(patch.object(navigation, "build_navigation_debug", plan))
        # Perception imports this symbol by name, so replace its bound alias.
        from robot_core import perception
        stack.enter_context(patch.object(perception, "build_navigation_debug", plan))
        yield
