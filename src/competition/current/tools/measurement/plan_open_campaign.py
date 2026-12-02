"""Plan and qualify nominal Open Challenge trials and between-run transfers offline."""

import argparse
from dataclasses import asdict, dataclass, replace
from itertools import product
import json
import math
from pathlib import Path
import random
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src/prod'))

from curve_pilot_core import arc_pose, wrap
from parking_precision_core import Pose, alignment_path
from robot_core.competition_parking import Bay, Position, _rect_gap
from robot_core.open_layout import SECTIONS


WIDTHS = (.6, 1.)
ROWS = {'outer': (.20, .40), 'middle': (.40, .60), 'inner': (.60, 1.)}
TRANSIT_LANE = .24
TRANSIT_RADIUS = .38
OPEN_OUTER_LANE = .30
OPEN_OUTER_RADIUS = .55
TURN_RADIUS = .275
RETURN_MARGIN = .045
START_BOX_CLEARANCE = .040
START_BOX_HEADING_DEG = 7.
LANDING_SPEED = .20
LONG_RETURN_SPEED = .70
LONG_RETURN_DISTANCE = 3.0
TIGHT_RETURN_GAP = .065
TIGHT_RETURN_SPEED = .30
LANDING_DISTANCE = .20
LANDING_POSITION_TOLERANCE_M = .025


def layout_rotations(widths):
    return tuple(widths[i:]+widths[:i] for i in range(4))


def physical_shapes():
    """Six width patterns up to rotation in bottom, left, top, right order."""
    return sorted({min(layout_rotations(w)) for w in product(WIDTHS, repeat=4)}, reverse=True)


def island(widths):
    bottom, left, top, right = widths
    return left, 3.-right, bottom, 3.-top


def rotate_pose(pose, side):
    x, y, h = pose
    for _ in range(side):
        x, y, h = y, 3.-x, h-math.pi/2
    return x, y, wrap(h)


def row_target(row, column, direction, *, setback=.035, lateral_offset=0.):
    h = math.pi if direction == 'CLOCK' else 0.
    outline = Bay.outline(Position(0., 0., h))
    lo, hi = ROWS[row]
    x = 1.+.5*column+setback-min(p[0] for p in outline)
    y = (lo+hi)/2+lateral_offset
    return x, y, h


def cases_for_shape(widths, seed, tier):
    seen = set()
    orientations = []
    for side, rotated in enumerate(layout_rotations(widths)):
        if rotated not in seen:
            orientations.append((side, rotated))
            seen.add(rotated)
    cases = []
    # Keep each heading in one block, even if the next start is on a new side.
    for direction, (side, relative) in product(('CLOCK', 'COUNTER'), orientations):
        preferred = int(direction == 'COUNTER')
        columns = (preferred,) if tier == 'core' else (preferred, 1-preferred)
        rows = ('middle',) if relative[0] == .6 else tuple(ROWS)
        for row, column in product(rows, columns):
            rng = random.Random(f'{seed}:{side}:{direction}:{row}:{column}')
            if relative[0] == .6:
                lateral = -.025+rng.uniform(-.006, .006)
            else:
                lateral = rng.uniform(-.014, .014) if row == 'middle' else rng.uniform(-.020, .020)
            setback = rng.uniform(.022, .047)
            target = rotate_pose(row_target(row, column, direction, setback=setback, lateral_offset=lateral), side)
            cases.append(dict(id=f'{SECTIONS[side]}-{direction.lower()}-{row}-{column+1}', side=SECTIONS[side],
                              side_index=side, direction=direction, row=row, column=column+1,
                              relative_widths_m=relative, setback_m=setback, lateral_offset_m=lateral,
                              rear_axle_pose_m_rad=target))
    return cases


def gap(pose, bounds):
    outline = Bay.outline(Position(*pose))
    outer = min(min(x, y, 3.-x, 3.-y) for x, y in outline)
    return min(outer, _rect_gap(outline, *bounds))


def sampled_arc(pose, distance, curvature):
    count = max(1, math.ceil(abs(distance)/.008))
    return tuple(arc_pose(*pose, distance*i/count, curvature) for i in range(count+1))


def connector(start, stop, travel):
    return tuple((p.x, p.y, p.h) for p in alignment_path(Pose(0., *start), Pose(0., *stop), travel))


def perimeter(lanes, direction, radius=TRANSIT_RADIUS):
    bottom, left, top, right = lanes
    xhi, yhi = 3.-right, 3.-top
    corners = ((left, bottom, math.pi), (left, yhi, math.pi/2), (xhi, yhi, 0.), (xhi, bottom, -math.pi/2))
    starts = [(x-radius*math.cos(h), y-radius*math.sin(h), h) for x, y, h in corners]
    loop = []
    for i, start in enumerate(starts):
        arc = sampled_arc(start, radius*math.pi/2, -1/radius)
        length = math.dist(arc[-1][:2], starts[(i+1) % 4][:2])
        loop.extend(arc[:-1])
        loop.extend(sampled_arc(arc[-1], length, 0.)[:-1])
    if direction == 'COUNTER':
        return tuple((x, y, wrap(h+math.pi)) for x, y, h in reversed(loop))
    return tuple(loop)


@dataclass(frozen=True)
class Leg:
    phase: str
    travel: int
    points: tuple
    minimum_gap_m: float
    distance_m: float
    speed_mps: float
    race_outer_profile: bool = False


def checked_leg(phase, travel, points, bounds, speed):
    clearance = min(gap(p, bounds) for p in points)
    if clearance < RETURN_MARGIN:
        raise ValueError(f'{phase} has {clearance*1000:.1f} mm body clearance')
    distance = sum(math.dist(a[:2], b[:2]) for a, b in zip(points, points[1:]))
    return Leg(phase, travel, points, clearance, distance, speed)


def local_start_landing(start, goal, bounds):
    """Land within the straight from a nearby same-heading stop, if it fits."""
    h = goal[2]
    forward = math.cos(h), math.sin(h)
    left = -forward[1], forward[0]
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    along = dx * forward[0] + dy * forward[1]
    across = dx * left[0] + dy * left[1]
    heading_error = abs(wrap(h - start[2]))
    if abs(across) <= .035 and .04 <= abs(along) <= 1.20 and heading_error <= math.radians(7.):
        travel = 1 if along > 0. else -1
        phase = 'forward_landing' if travel > 0 else 'reverse_landing'
        try:
            path = connector(start, goal, travel)
        except ValueError:
            path = ()
        if path:
            try:
                return (checked_leg(phase, travel, path, bounds, LANDING_SPEED),)
            except ValueError:
                # A slow reverse escape must improve clearance from rest
                # and regain the ordinary margin before finishing.
                if travel < 0:
                    gaps = [gap(p, bounds) for p in path]
                    if (.035 <= gaps[0] < RETURN_MARGIN and min(gaps) >= gaps[0]-.001
                            and min(gaps[len(gaps)//2:]) >= RETURN_MARGIN):
                        distance = sum(math.dist(a[:2], b[:2]) for a, b in zip(path, path[1:]))
                        return (Leg(phase, travel, path, min(gaps), distance, .12),)
    # The Open straights can differ by 380 mm. A checked local lane
    # change can return from the inside finish without a perimeter lap.
    if .15 <= along <= 1.20 and abs(across) <= .18 and heading_error <= math.radians(18.):
        try:
            path = connector(start, goal, 1)
            return (checked_leg('forward_landing', 1, path, bounds, LANDING_SPEED),)
        except ValueError:
            pass
    if not (.15 <= along <= .75 and .05 <= abs(across) <= .44 and heading_error <= math.radians(18.)):
        return None
    for retreat in (.42, .52, .62, .72):
        for offset in (.055, .03, 0.):
            lateral = math.copysign(offset, across)
            dock = (start[0] - retreat * forward[0] + lateral * left[0],
                    start[1] - retreat * forward[1] + lateral * left[1], h)
            try:
                reverse = checked_leg('reverse_alignment', -1, connector(start, dock, -1), bounds, LANDING_SPEED)
                landing = checked_leg('forward_landing', 1, connector(dock, goal, 1), bounds, LANDING_SPEED)
            except ValueError:
                continue
            if min(reverse.minimum_gap_m, landing.minimum_gap_m) >= RETURN_MARGIN + .005:
                return reverse, landing
    return None


def reverse_corner_retreats(start, heading, side, bounds):
    """Give a stopped, angled rear axle room to join the forward corridor."""
    x, y, _ = rotate_pose(start, -side % 4)
    if not (1. <= x <= 2. and 0. < y <= .80):
        return
    turn = wrap(heading-start[2])
    if not math.radians(18.) < abs(turn) <= math.radians(85.):
        return
    for radius in (.38, .32, .45):
        arc = sampled_arc(start, -radius*abs(turn), -math.copysign(1./radius, turn))
        for extension in (.45, .58, .32, .70):
            retreat = arc + sampled_arc(arc[-1], -extension, 0.)[1:]
            try:
                reverse = checked_leg('reverse_corner_alignment', -1, retreat, bounds, .12)
            except ValueError:
                continue
            if reverse.minimum_gap_m >= .065:
                yield reverse


def reverse_corner_landing(start, goal, side, bounds):
    """Back out of an angled finish, then land on the same straight."""
    for reverse in reverse_corner_retreats(start, goal[2], side, bounds):
        try:
            landing = checked_leg('forward_landing', 1, connector(reverse.points[-1], goal, 1), bounds, LANDING_SPEED)
        except ValueError:
            continue
        if landing.distance_m >= LANDING_DISTANCE and landing.minimum_gap_m >= .065:
            return reverse, landing
    return None


def return_on_loop(start, goal, side, direction, bounds):
    # Transit on the same outer-lane geometry as the Open race. Change lanes
    # only on the destination straight. The slow final approach stays in effect.
    loop = perimeter([OPEN_OUTER_LANE]*4, direction, OPEN_OUTER_RADIUS)
    ahead = math.cos(goal[2]), math.sin(goal[2])
    straight_finish = .12
    landing_start = tuple(goal[i] - straight_finish*ahead[i] for i in range(2)) + (goal[2],)
    landings = []
    for i, pose in enumerate(loop):
        if i % 4 or abs(wrap(pose[2]-goal[2])) > .025:
            continue
        along = sum((landing_start[k]-pose[k])*ahead[k] for k in range(2))
        if not .12 <= along <= .80 or math.dist(pose[:2], landing_start[:2]) > .85:
            continue
        try:
            entry = connector(pose, landing_start, 1)
            tail = entry+sampled_arc(landing_start, straight_finish, 0.)[1:-1]+(goal,)
            if min(gap(p, bounds) for p in tail) >= RETURN_MARGIN:
                landings.append((i, tail))
        except ValueError:
            continue
    if landings:
        joins = sorted((math.dist(start[:2], p[:2]), i, p) for i, p in enumerate(loop) if i % 5 == 0)
        for distance, join, p in joins:
            if distance > 1.30:
                break
            if abs(wrap(start[2]-p[2])) > math.pi/2:
                continue
            try:
                entry = (start, p) if distance <= .012 and abs(wrap(start[2]-p[2])) <= math.radians(3.) else connector(start, p, 1)
                if min(gap(q, bounds) for q in entry) < RETURN_MARGIN:
                    continue
            except ValueError:
                continue
            for finish, tail in sorted(landings, key=lambda item: (item[0]-join) % len(loop)):
                count = (finish-join) % len(loop)
                if count < 24:
                    continue
                cruise = tuple(loop[(join+i) % len(loop)] for i in range(1, count))
                try:
                    leg = checked_leg('forward_return', 1, entry+cruise+tail, bounds, LONG_RETURN_SPEED)
                    return replace(leg, race_outer_profile=True)
                except ValueError:
                    continue

    # Preserve the checked tighter connector for starts that cannot reach the
    # standard route from their current pose.
    lanes = [TRANSIT_LANE]*4
    lanes[side] = rotate_pose(goal, -side % 4)[1]
    for radius in (TRANSIT_RADIUS, .33, .43):
        loop = perimeter(lanes, direction, radius)
        if min(gap(p, bounds) for p in loop) < RETURN_MARGIN:
            continue
        ahead = math.cos(goal[2]), math.sin(goal[2])
        finish = min((i for i, p in enumerate(loop)
                      if (goal[0]-p[0])*ahead[0]+(goal[1]-p[1])*ahead[1] > 1.e-6),
                     key=lambda i: math.dist(loop[i][:2], goal[:2]))
        candidates = [(math.dist(start[:2], p[:2]), i, p) for i, p in enumerate(loop)
                      if i % 5 == 0 and math.dist(start[:2], p[:2]) <= 1.30]
        for distance, join, p in sorted(candidates):
            if abs(wrap(start[2]-p[2])) > math.pi/2:
                continue
            if distance <= .012 and abs(wrap(start[2]-p[2])) <= math.radians(3.):
                entry = (start, p)
            else:
                try:
                    entry = connector(start, p, 1)
                except ValueError:
                    continue
            count = (finish-join) % len(loop)
            tail = tuple(loop[(join+i) % len(loop)] for i in range(1, count+1))
            if abs(wrap(loop[finish][2]-goal[2])) > .025:
                continue
            points = entry+tail
            # Always include a straight 200 mm landing, even if the shortest arc
            # would approach the target from very close behind.
            if sum(math.dist(a[:2], b[:2]) for a, b in zip(points[len(entry)-1:], points[len(entry):])) < LANDING_DISTANCE+.02:
                continue
            try:
                leg = checked_leg('forward_return', 1, points+(goal,), bounds, .45)
                if leg.distance_m >= LONG_RETURN_DISTANCE:
                    return Leg(leg.phase, leg.travel, leg.points, leg.minimum_gap_m, leg.distance_m, LONG_RETURN_SPEED)
                if leg.minimum_gap_m < TIGHT_RETURN_GAP:
                    return Leg(leg.phase, leg.travel, leg.points, leg.minimum_gap_m, leg.distance_m, TIGHT_RETURN_SPEED)
                return leg
            except ValueError:
                continue
    raise ValueError('No bounded forward return from the measured pose')


def turnaround(start, direction, bounds):
    """Three stopped 60-degree arcs reverse heading at the same rear-axle point."""
    legs = []
    sign = -1 if direction == 'CLOCK' else 1
    for travel in (1, -1, 1):
        points = sampled_arc(start, travel*TURN_RADIUS*math.pi/3, travel*sign/TURN_RADIUS)
        legs.append(checked_leg('turnaround', travel, points, bounds, .12))
        start = points[-1]
    return legs


def staged_landing(start, goal, side, direction, bounds):
    x, _, h = rotate_pose(goal, -side % 4)
    forward = 1. if math.cos(h) > 0. else -1.
    ahead = math.cos(goal[2]), math.sin(goal[2])
    approach = (goal[0]-.22*ahead[0], goal[1]-.22*ahead[1], goal[2])
    finish = checked_leg('forward_landing', 1, connector(approach, goal, 1), bounds, LANDING_SPEED)
    for offset in (-1.0, -.85, -.70, .52, .65, .80, 1.):
        station = x+forward*offset
        if not .64 <= station <= 2.36:
            continue
        dock = rotate_pose((station, TRANSIT_LANE, h), side)
        travel = 1 if offset < 0. else -1
        try:
            stage = checked_leg('landing_alignment', travel, connector(dock, approach, travel), bounds, LANDING_SPEED)
        except ValueError:
            if travel < 0:
                continue
            try:
                landing = (checked_leg('forward_landing', 1, connector(dock, goal, 1), bounds, LANDING_SPEED),)
            except ValueError:
                continue
        else:
            landing = (stage, finish)
        try:
            cruise = return_on_loop(start, dock, side, direction, bounds)
        except ValueError:
            continue
        return (cruise, *landing)
    raise ValueError('No checked straight staging route for this landing')


def turnaround_progress(start, direction, bounds, dock=None):
    """Recognize a stationary pose at a checked turnaround waypoint."""
    if dock is None:
        dock = staging_target(direction)['rear_axle_pose_m_rad']
    for count, leg in enumerate(turnaround(dock, direction, bounds), 1):
        endpoint = leg.points[-1]
        if (math.dist(start[:2], endpoint[:2]) <= .018
                and abs(wrap(start[2]-endpoint[2])) <= math.radians(4.)):
            return count
    return 0


def stopped_turnaround_remainder(start, direction, bounds, dock=None):
    dock = staging_target(direction)['rear_axle_pose_m_rad'] if dock is None else dock
    _, reverse, forward = turnaround(dock, direction, bounds)
    sign = -1 if direction == 'CLOCK' else 1
    remaining_forward = sign*wrap(forward.points[-1][2]-start[2])
    if math.radians(7.) <= remaining_forward <= math.pi/3 and any(
            math.dist(start[:2], p[:2]) <= .025 and abs(wrap(start[2]-p[2])) <= math.radians(4.)
            for p in forward.points):
        tail = sampled_arc(start, .275*remaining_forward, sign/.275)
        return (checked_leg('turnaround', 1, tail, bounds, .12),)
    if not any(math.dist(start[:2], p[:2]) <= .025 and abs(wrap(start[2]-p[2])) <= math.radians(4.)
               for p in reverse.points):
        raise ValueError('The stopped pose is outside the checked remainder of the turn')
    remaining = sign*wrap(reverse.points[-1][2]-start[2])
    if not math.radians(7.) <= remaining <= math.pi/3:
        raise ValueError('The stopped turn does not have an unambiguous remaining angle')
    for radius in (.25, .245):
        back = sampled_arc(start, -radius*remaining, -sign/radius)
        ahead = sampled_arc(back[-1], radius*math.pi/3, sign/radius)
        if (min(gap(p, bounds) for p in (*back,*ahead)) < .055
                or abs(wrap(ahead[-1][2]-forward.points[-1][2])) > math.radians(2.)):
            continue
        return (checked_leg('turnaround', -1, back, bounds, .12),
                checked_leg('turnaround', 1, ahead, bounds, .12))
    raise ValueError('No checked two-leg recovery from the stopped turn')


def plan_return(start, direction, target, widths, *, completed_turns=0, turn_dock=None, recover_turn=False,
                resume_landing=False, resume_corner=False):
    """Plan from a qualified rest pose. Call again after any interrupted leg."""
    bounds = island(widths)
    goal = tuple(target['rear_axle_pose_m_rad'])
    side = target['side_index']
    if resume_corner and direction == target['direction']:
        turn = wrap(goal[2]-start[2])
        signed_turn = turn if direction == 'COUNTER' else -turn
        ahead = math.cos(goal[2]), math.sin(goal[2])
        if math.radians(20.) <= signed_turn <= math.radians(85.) and math.dist(start[:2], goal[:2]) <= 1.60:
            for radius in (.27, .30, .33, .36, .40):
                arc = sampled_arc(start, radius*abs(turn), math.copysign(1./radius, turn))
                if sum((end-origin)*axis for end, origin, axis in zip(goal[:2], arc[-1][:2], ahead)) < .45:
                    continue
                try:
                    landing = connector(arc[-1], goal, 1)
                    return (checked_leg('forward_landing', 1, (*arc, *landing[1:]), bounds, LANDING_SPEED),)
                except ValueError:
                    continue
    if resume_landing:
        if (direction != target['direction'] or not .15 <= math.dist(start[:2], goal[:2]) <= 1.20
                or abs(wrap(start[2]-goal[2])) > math.radians(18.)):
            raise ValueError('The braked pose is outside the checked forward landing area')
        return (checked_leg('forward_landing', 1, connector(start, goal, 1), bounds, LANDING_SPEED),)
    if direction != target['direction']:
        if recover_turn:
            legs = stopped_turnaround_remainder(start, direction, bounds, turn_dock)
            start = legs[-1].points[-1]
        elif completed_turns:
            if turn_dock is None:
                turn_dock = staging_target(direction)['rear_axle_pose_m_rad']
            if turnaround_progress(start, direction, bounds, turn_dock) != completed_turns:
                raise ValueError('The independently fitted pose no longer matches the stopped turnaround waypoint')
            turns = turnaround(turn_dock, direction, bounds)
            legs = turns[completed_turns:]
            start = turns[-1].points[-1] if legs else start
        else:
            heading = staging_target(direction)['rear_axle_pose_m_rad'][2]
            wide_turns = []
            for turn_side, width in enumerate(widths):
                if width != 1.:
                    continue
                dock = rotate_pose((1.5, .44, heading), turn_side)
                try:
                    turns = turnaround(dock, direction, bounds)
                    entry = return_on_loop(start, dock, turn_side, direction, bounds)
                    exit_legs = plan_return(turns[-1].points[-1], target['direction'], target, widths)
                except ValueError:
                    continue
                wide_turns.append((entry, *turns, *exit_legs))
            if wide_turns:
                return min(wide_turns, key=lambda legs: sum(leg.distance_m/leg.speed_mps for leg in legs))
            dock = staging_target(direction)['rear_axle_pose_m_rad']
            turns = turnaround(dock, direction, bounds)
            legs = [return_on_loop(start, dock, 0, direction, bounds), *turns]
            start = turns[-1].points[-1]
    else:
        legs = []
        if 'row' in target:
            local = local_start_landing(start, goal, bounds)
            if local is not None:
                return local
            corner = reverse_corner_landing(start, goal, side, bounds)
            if corner is not None:
                return corner
        heading_error = abs(wrap(start[2]-goal[2]))
        distance = math.dist(start[:2], goal[:2])
        staging = staging_target(direction)['rear_axle_pose_m_rad']
        if (side == 0 and 'row' in target and math.dist(start[:2], staging[:2]) <= .05
                and abs(wrap(start[2]-staging[2])) <= math.radians(5.)):
            # Back up along the outer straight to make room for one slow lane change.
            h = staging[2]
            for retreat in (.84, .93):
                dock = (start[0]-retreat*math.cos(h), start[1], h)
                try:
                    back = checked_leg('reverse_alignment', -1, connector(start, dock, -1), bounds, LANDING_SPEED)
                    landing = checked_leg('forward_landing', 1, connector(dock, goal, 1), bounds, LANDING_SPEED)
                except ValueError:
                    continue
                return back, landing
        if distance <= 1.20 and heading_error <= math.radians(5.):
            dx, dy = goal[0]-start[0], goal[1]-start[1]
            along = math.cos(goal[2])*dx+math.sin(goal[2])*dy
            across = math.cos(goal[2])*dy-math.sin(goal[2])*dx
            if along >= .22 and abs(across) <= .025:
                try:
                    return (checked_leg('forward_landing', 1, connector(start, goal, 1), bounds, LANDING_SPEED),)
                except ValueError:
                    pass
        if heading_error < math.radians(12.) and distance < .72:
            for distance in (.52, .68, .84):
                approach = (goal[0]-distance*math.cos(goal[2]), goal[1]-distance*math.sin(goal[2]), goal[2])
                try:
                    back = checked_leg('reverse_alignment', -1, connector(start, approach, -1), bounds, LANDING_SPEED)
                    finish = checked_leg('forward_landing', 1, connector(approach, goal, 1), bounds, LANDING_SPEED)
                except ValueError:
                    continue
                return (back, finish)
    try:
        landing = (return_on_loop(start, goal, side, target['direction'], bounds),)
    except ValueError:
        try:
            landing = staged_landing(start, goal, side, target['direction'], bounds)
        except ValueError:
            x, y, _ = start
            current_side = min(range(4), key=(y, x, 3.-y, 3.-x).__getitem__)
            if direction == target['direction'] and current_side != side:
                heading = rotate_pose(staging_target(direction)['rear_axle_pose_m_rad'], current_side)[2]
                for reverse in reverse_corner_retreats(start, heading, current_side, bounds):
                    try:
                        onward = (return_on_loop(reverse.points[-1], goal, side, direction, bounds),)
                    except ValueError:
                        try:
                            onward = staged_landing(reverse.points[-1], goal, side, direction, bounds)
                        except ValueError:
                            continue
                    return (reverse, *onward)
            raise
    return (*legs, *landing)


def landing_cap(remaining, speed, deceleration=.85, command_delay=.12):
    """Begin braking early enough to arrive at the last 200 mm at 0.20 m/s."""
    available = max(0., remaining-LANDING_DISTANCE-speed*command_delay)
    return min(speed, math.sqrt(LANDING_SPEED**2+2.*deceleration*available))


def trial_brake_confirmed(samples, target, widths, now):
    """Check distinct stationary observations and the whole body in its requested box."""
    if len(samples) < 5 or not all(0. < b['t']-a['t'] <= .12 for a, b in zip(samples, samples[1:])):
        return False
    if samples[-1]['t']-samples[0]['t'] < .15 or not 0 <= now-samples[-1]['t'] <= .12:
        return False
    side = target['side_index']
    goal = target['rear_axle_pose_m_rad']
    lo, hi = ROWS[target['row']]
    xlo = 1.+.5*(target['column']-1)
    for sample in samples:
        pose = sample['pose']
        if (not all(math.isfinite(v) for v in (*pose, sample['map_age_s'], sample['speed_mps'], sample['yaw_rate_rad_s']))
                or not 0. <= sample['map_age_s'] < .20 or abs(sample['speed_mps']) > .025
                or abs(sample['yaw_rate_rad_s']) > math.radians(6.)
                or math.dist(pose[:2], goal[:2]) > LANDING_POSITION_TOLERANCE_M
                or abs(wrap(pose[2]-goal[2])) > math.radians(START_BOX_HEADING_DEG)
                or gap(pose, island(widths)) < START_BOX_CLEARANCE):
            return False
        outline = Bay.outline(Position(*rotate_pose(pose, -side % 4)))
        if (not all(xlo <= x <= xlo+.5 and lo <= y <= hi for x, y in outline)
                or not 0. <= min(x for x, _ in outline)-xlo <= .10):
            return False
    return True


def predicted_finish(case):
    direction = case['direction']
    return rotate_pose((1.80 if direction == 'CLOCK' else 1.20, .25,
                        math.pi if direction == 'CLOCK' else 0.), case['side_index'])


def staging_target(direction='CLOCK'):
    # This point stays outside every nominal island throughout a layout change.
    return dict(side_index=0, direction=direction,
                rear_axle_pose_m_rad=(1.5, TRANSIT_LANE, math.pi if direction == 'CLOCK' else 0.))


def summarize_return(legs):
    return dict(legs=len(legs), phases=[leg.phase for leg in legs],
                minimum_gap_mm=round(1000*min(leg.minimum_gap_m for leg in legs), 1),
                distance_m=round(sum(leg.distance_m for leg in legs), 2),
                constant_speed_travel_s=round(sum(leg.distance_m/leg.speed_mps for leg in legs), 2))


def build_campaign(tier, seed):
    groups = []
    for i, widths in enumerate(physical_shapes()):
        cases = cases_for_shape(widths, seed+i, tier)
        start, direction = staging_target()['rear_axle_pose_m_rad'], 'CLOCK'
        for current in cases:
            try:
                current['rehearsal_reset'] = summarize_return(plan_return(start, direction, current, widths))
            except ValueError as error:
                current['rehearsal_reset'] = dict(held=str(error))
            start, direction = predicted_finish(current), current['direction']
        try:
            stage = summarize_return(plan_return(start, direction, staging_target(), widths))
        except ValueError as error:
            stage = dict(held=str(error))
        left, right, bottom, top = island(widths)
        groups.append(dict(id=f'shape-{i+1}', widths_m=dict(zip(SECTIONS, widths)), island_field_m=island(widths),
                           dimensions_m=(round(right-left, 1), round(top-bottom, 1)), cases=cases,
                           staging_reset=stage))
    resets = [row['rehearsal_reset'] for group in groups for row in group['cases']]
    resets.extend(group['staging_reset'] for group in groups)
    return dict(tier=tier, seed=seed, trial_count=sum(len(group['cases']) for group in groups),
                nominal_resets_qualified=sum('held' not in reset for reset in resets),
                nominal_resets_held=sum('held' in reset for reset in resets),
                nominal_reset_travel_minutes=round(sum(reset.get('constant_speed_travel_s', 0.) for reset in resets)/60, 1),
                groups=groups)


def run_block(group, journal, owner, speed_mps):
    """Execute one shape through a motion owner and preserve verified runs on resume.

    The owner checks live geometry and controller authority on every leg. Its
    competition entry point receives the speed cap and recording destination.
    The campaign's known layout and expected start stay on the test side.
    """
    if speed_mps not in (1.20, 1.30):
        raise ValueError('Use a qualified campaign speed of 1.20 or 1.30 m/s')
    if not owner.layout_confirmed(group['island_field_m']):
        raise RuntimeError('The installed island differs from the selected shape')
    journal.parent.mkdir(parents=True, exist_ok=True)
    widths = tuple(group['widths_m'][side] for side in SECTIONS)
    complete = set()
    if journal.exists():
        for line in journal.read_text(encoding='utf-8').splitlines():
            row = json.loads(line)
            if (row['shape'] == group['id'] and row['speed_mps'] == speed_mps
                    and row['outcome'] == 'complete'):
                complete.add((row['case'], tuple(row['target_pose'])))

    def record(case, outcome, **detail):
        result = dict(shape=group['id'], case=case['id'], speed_mps=speed_mps, outcome=outcome,
                      target_pose=case['rear_axle_pose_m_rad'], **detail)
        with journal.open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(result, allow_nan=False)+'\n')

    def move(target):
        for attempt in range(2):
            now, observed, direction = owner.stationary_pose()
            if (not observed or not 0 <= now-observed[-1]['t'] <= .12
                    or not 0 <= observed[-1]['map_age_s'] < .20
                    or abs(observed[-1]['speed_mps']) > .025):
                return False
            if 'row' in target and trial_brake_confirmed(observed, target, widths, now):
                return True
            if 'row' not in target and math.dist(observed[-1]['pose'][:2], target['rear_axle_pose_m_rad'][:2]) <= .015:
                if abs(wrap(observed[-1]['pose'][2]-target['rear_axle_pose_m_rad'][2])) <= math.radians(4.):
                    return True
            legs = plan_return(observed[-1]['pose'], direction, target, widths)
            result = owner.run_legs(legs)
            if result == 'settled':
                now, observed, _ = owner.stationary_pose()
                if 'row' in target:
                    if trial_brake_confirmed(observed, target, widths, now):
                        return True
                elif observed and 0 <= now-observed[-1]['t'] <= .12:
                    p, goal = observed[-1]['pose'], target['rear_axle_pose_m_rad']
                    if (abs(observed[-1]['speed_mps']) <= .025 and math.dist(p[:2], goal[:2]) <= .025
                            and abs(wrap(p[2]-goal[2])) <= math.radians(4.)):
                        return True
            if result not in ('settled', 'recoverable_stop'):
                return False
            owner.brake()
        return False

    for case in group['cases']:
        if (case['id'], tuple(case['rear_axle_pose_m_rad'])) in complete:
            continue
        trial = {}
        try:
            if not move(case):
                raise RuntimeError('Did not verify a fresh stationary pose in the selected start zone')
            capture = owner.arm_recording(group['id'], case['id'], speed_mps)
            trial = owner.run_open(speed_mps, capture)
            if (not trial['finished'] or trial['laps'] != 3 or trial['mode'] != 'free'
                    or trial['direction'] != case['direction'] or not trial['capture_verified']):
                raise RuntimeError(f"Trial or native capture did not complete: {trial.get('reason', 'see capture')}")
        except (RuntimeError, ValueError, OSError) as error:
            owner.brake()
            record(case, 'held', reason=str(error), receipt=str(trial.get('receipt', '')))
            return False
        except BaseException:
            owner.brake()
            raise
        record(case, 'complete', receipt=str(trial['receipt']))
    try:
        return move(staging_target())
    finally:
        owner.brake()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--tier', choices=('core', 'full'), default='core')
    parser.add_argument('--seed', type=int, default=20261129)
    args = parser.parse_args()
    report = build_campaign(args.tier, args.seed)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n', encoding='utf-8')
    print({k: v for k, v in report.items() if k != 'groups'})


if __name__ == '__main__':
    main()
