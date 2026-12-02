"""Distance-based limits for the live obstacle survey."""

from dataclasses import replace
import math


STRAIGHT_MPS = 1.40
DISCOVERY_MPS = 1.00
UNRESOLVED_MPS = .80
CAUTION_DISTANCE_M = .90
DECEL_MPS2 = .95
ACCEL_MPS2 = 1.00
BRAKING_RESERVE_M = .09
GATE_ACCEL_MPS2 = 2.20
GATE_BRAKE_MPS2 = 1.70
GATE_BRAKE_RESERVE_M = .11
CORNER_LANES_CM = (20, 40, 50, 60, 80)
FAST_CORNER_TRANSITIONS = frozenset({(20, 20), (20, 40), (40, 40), (50, 50)})
# The commanded-speed profile is not a tire-friction measurement.
LATERAL_ACCEL_MPS2 = 4.0
CURVATURE_HALF_SPAN_M = .07
FRONT_FROM_AXLE_M = .1968
REAR_FROM_AXLE_M = .0335
HALF_WIDTH_M = .064
LIDAR_FROM_AXLE_M = .0975
CORNER_LIDAR_ENTRY_M = .05
OBSERVATION_OFFSET_M = .08
OBSERVATION_WAIT_S = .50
OBSERVATION_DECEL_MPS2 = 1.40
OBSERVATION_RESERVE_M = .055
OBSERVATION_MIN_ADVANCE_MPS = .15
OBSERVATION_STOP_RESERVE_M = .027
OBSERVATION_CREEP_MPS = .22
UNKNOWN_EXIT_CREEP_MPS = OBSERVATION_MIN_ADVANCE_MPS
CLOSE_SIGN_NOSE_GAP_M = .14
ROLLING_OBSERVATION_MPS = .35
ROLLING_OBSERVATION_REACTION_S = .24
ROLLING_OBSERVATION_DECEL_MPS2 = .95
ROLLING_OBSERVATION_POSE_RESERVE_M = .035
ROLLING_PREVIEW_DISTANCE_M = .92
ROLLING_PREVIEW_RESERVE_M = .060

WIDE_CORNER_LAYOUT = frozenset((
    ('bottom_60_0', 'GREEN', 100), ('bottom_60_100', 'GREEN', 150),
    ('left_40_0', 'RED', 100), ('left_60_100', 'RED', 150),
    ('top_60_0', 'RED', 100), ('top_40_100', 'RED', 50),
    ('right_60_100', 'RED', 100), ('right_60_0', 'GREEN', 50),
))
# Field coordinates from the corner-connector sweep. The A gate remains on
# its surveyed gate line, with the first tangent of the curve before it.
WIDE_AB = ((1.12,.4), (1.00885,.4), (.8977,.4), (.6,.5455), (.6,.77275), (.6,1.))
WIDE_FG = ((2.6,1.), (2.6,.82), (2.6,.64), (2.36,.4), (2.18,.4), (2.,.4))


def bezier_pose(points, t):
    def evaluate(values):
        n = len(values)-1
        return sum(math.comb(n,i)*(1-t)**(n-i)*t**i*value for i,value in enumerate(values))

    x, y = zip(*points)
    dx, dy = (evaluate(tuple(b-a for a,b in zip(values,values[1:]))) for values in (x,y))
    return evaluate(x)-1.5, evaluate(y)-1.5, math.degrees(math.atan2(dy,dx))


class LockedCornerGeometry:
    """Fit the two screened curves into the existing gate and path sampler."""

    def __init__(self, navigation):
        self.nav = navigation
        self.base_waypoints = navigation._get_cached_waypoints
        self.base_segment = navigation._fixed_waypoint_segment
        self.enabled = False
        self.source = None
        self.variant = None
        self.segments = {}

    @property
    def active(self):
        return self.enabled and self.variant is not None

    def waypoints(self, direction, obstacles, args):
        base, replanned = self.base_waypoints(direction, obstacles, args)
        if not self.enabled or direction != 'CLOCK':
            return base, replanned
        if base is not self.source:
            self.source = base
            self.variant = self.build(base)
        return (self.variant if self.variant is not None else base), replanned

    def build(self, base):
        self.segments.clear()
        gates = {point.id: point for point in base}
        chosen = ('bottom_gate_0_outer_pass','left_gate_0_inner_pass',
                  'right_gate_0_outer_pass','bottom_gate_2_outer_pass')
        if not all(gate in gates for gate in chosen):
            return None
        a, b, f, g = (gates[gate] for gate in chosen)
        for point, (x,y) in zip((a,b,f,g), ((1.,.4),(.6,1.),(2.6,1.),(2.,.4)), strict=True):
            if math.hypot(point.x+1.5-x,point.y+1.5-y) > .004:
                return None

        lo, hi = 0., 1.
        for _ in range(30):
            mid = (lo+hi)*.5
            if bezier_pose(WIDE_AB,mid)[0] > -.5:
                lo = mid
            else:
                hi = mid
        gate_t = (lo+hi)*.5
        x,y,h = bezier_pose(WIDE_AB,gate_t)
        shifted_a = replace(a, x=a.x, y=y, heading_deg=h)
        x,y,h = bezier_pose(WIDE_AB,0.)
        start = replace(a, id='wide_bottom_left_entry', x=x, y=y, heading_deg=h,
                        s_m=a.s_m-.12, kind='corner', reason='corner_wide_bottom_left_entry', obstacle_id='')
        self.segments.update({(start,shifted_a):(WIDE_AB,0.,gate_t), (shifted_a,b):(WIDE_AB,gate_t,1.),
                              (f,g):(WIDE_FG,0.,1.)})
        removed = ('bottom_to_left_outer_pass_to_inner_pass_', 'right_to_bottom_outer_pass_to_outer_pass_')
        points = [shifted_a if point == a else point for point in base if not point.id.startswith(removed)]
        points.append(start)
        return sorted(points,key=lambda point:point.s_m)

    def segment(self, start, end, sample_step, tangent_scale, direction):
        curve = self.segments.get((start,end)) if self.active else None
        if curve is None:
            return self.base_segment(start,end,sample_step,tangent_scale,direction)
        points, first, last = curve
        intervals = max(2, math.ceil((last-first)*1.5/sample_step))
        result = []
        for index in range(intervals+1):
            x,y,h = bezier_pose(points,first+(last-first)*index/intervals)
            result.append((x,y,math.radians(h),self.nav._project_to_direction(x,y,h,direction)))
        return tuple(result)


def brake_cap(speed, distance, reserve=BRAKING_RESERVE_M, decel=DECEL_MPS2):
    return math.sqrt(speed**2+2*decel*max(0., distance-reserve))


def path_speed_cap(path, direction, *, join_corner_limits=False, decel=DECEL_MPS2):
    """Brake before each tight part of the sampled path, including its entry."""
    cap = STRAIGHT_MPS
    left, right = 0, 0
    previous_primitive = None
    corner_entry = 0.
    for index, point in enumerate(path):
        distance = float(point.get('distance_m', 0.))
        if distance > 1.15:
            break
        primitive = point.get('primitive')
        if primitive != previous_primitive:
            previous_primitive = primitive
            corner_entry = distance
        target = STRAIGHT_MPS
        if direction == 'CLOCK' and primitive == 'top_left_arc':
            target = min(target, 1.00)
        # A one-millimetre segment at the moving projection has an unreliable
        # point curvature. Use the circle through positions spanning the turn.
        while left+1 < index and path[left+1]['distance_m'] <= distance-CURVATURE_HALF_SPAN_M:
            left += 1
        while right < len(path) and path[right]['distance_m'] < distance+CURVATURE_HALF_SPAN_M:
            right += 1
        if distance-path[left]['distance_m'] >= CURVATURE_HALF_SPAN_M and right < len(path):
            a, c = path[left], path[right]
            ux, uy = point['x']-a['x'], point['y']-a['y']
            vx, vy = c['x']-point['x'], c['y']-point['y']
            area = abs(ux*vy-uy*vx)
            if area > 1e-12:
                radius = math.hypot(ux,uy)*math.hypot(vx,vy)*math.hypot(ux+vx,uy+vy)/(2*area)
                # The matched field baseline already traversed these bends
                # at 1 m/s. Use the radius to allocate the extra speed above it.
                target = min(target, max(DISCOVERY_MPS, math.sqrt(LATERAL_ACCEL_MPS2*radius)))
        # A locked route can have more than one tight part of the same bend.
        # Approach its lowest remaining limit from the entry, so passing the
        # first tight part cannot release acceleration before the next one.
        if join_corner_limits and primitive and primitive.endswith('_arc'):
            distance = corner_entry
        cap = min(cap, brake_cap(target, distance, decel=decel))
    return cap


class DiscoverySpeedProfile:
    def __init__(self, navigation, direction, *, gate_observations=False, rolling_observation=False,
                 rolling_preview=False):
        self.nav = navigation
        self.direction = direction
        self.gate_observations = gate_observations
        self.rolling_observation = rolling_observation
        self.rolling_preview = rolling_preview
        self.gates = {}
        self.preceding_stop = {}
        self.corner_stop = {}
        self.observation_stops = []
        self.straights = {}
        for section in navigation.ORDER_CLOCK:
            order = navigation._gate_order_for_section(section, direction)
            section_straight = navigation._primitive_by_name(direction, section+'_straight')
            self.straights[section] = section_straight
            for idx in order:
                key = (section, idx)
                self.gates[key] = navigation._section_route_s(section, direction, navigation.GATE_ALONGS_M[idx])
            for previous, current in zip(order, order[1:]):
                self.preceding_stop[(section, current)] = self.gates[section, previous] - FRONT_FROM_AXLE_M - .02
            incoming = navigation._previous_section(section, direction)
            straight = navigation._primitive_by_name(direction, incoming+'_straight')
            end_of_straight = straight.start_s_m + straight.length_m
            self.preceding_stop[(section, order[0])] = end_of_straight + CORNER_LIDAR_ENTRY_M - LIDAR_FROM_AXLE_M
            normal = math.radians(straight.heading_deg)
            self.corner_stop[(section, order[0])] = straight.end_xy, (math.cos(normal), math.sin(normal))
            self.observation_stops.append((
                'corner', end_of_straight, straight.end_xy, straight.heading_deg,
                tuple((section, idx) for idx in order[:2])))
            self.observation_stops.append((
                'section', section_straight.start_s_m, section_straight.start_xy,
                section_straight.heading_deg, ((section, order[-1]),)))
        self.crossed = set()
        self.previous_s = None
        self.frozen = None
        self.generation = None
        self.previous_cap = None
        self.cautious_pass = None
        self.observation_rest = {}
        self.observation_creep = set()
        self.rolling_gate = None
        self.observation_reason = ''
        self.observation_exit_gate = None
        self.starting_gates = None
        self.observation_trace = None
        self.observation_hold_trace = None
        self.observation_hold_key = None

    def corner_transition(self, section, decisions):
        outgoing = self.nav._next_section(section, self.direction)
        last = self.nav._gate_order_for_section(section, self.direction)[-1]
        first = self.nav._gate_order_for_section(outgoing, self.direction)[0]
        incoming_gate = decisions.get((section, last), {})
        exit_gate = decisions.get((outgoing, first), {})
        lanes = tuple(round(gate.get('lane_m', 0.)*100) for gate in (incoming_gate, exit_gate))
        if any(lane not in CORNER_LANES_CM for lane in lanes):
            return '', DISCOVERY_MPS, 'unresolved_gate'
        start, end = lanes
        transition = f'{start}->{end}'
        if lanes in FAST_CORNER_TRANSITIONS:
            return transition, 1.3, 'long_corner'
        return transition, DISCOVERY_MPS, 'standard_corner'

    def gate_speed_cap(self, result, pose):
        """Match straight acceleration and braking to the adjacent corner speeds."""
        section = result.get('section')
        if section not in self.straights:
            return DISCOVERY_MPS
        decisions = {(gate['section'], gate['gate_idx']): gate
                     for gate in result.get('gate_decisions', ())}
        transition, exit_cap, reason = self.corner_transition(section, decisions)
        result['obstacle_corner_speed_transition'] = transition
        result['obstacle_corner_speed_cap_mps'] = exit_cap
        result['obstacle_corner_speed_reason'] = reason
        primitive = result.get('primitive', '')
        on_arc = primitive.endswith('_arc')
        if not on_arc and primitive != section+'_straight':
            return DISCOVERY_MPS
        straight_section = self.nav._next_section(section, self.direction) if on_arc else section
        straight = self.straights[straight_section]
        heading = math.radians(straight.heading_deg)
        ux, uy = math.cos(heading), math.sin(heading)
        x, y = straight.start_xy
        along = (pose.x-x)*ux + (pose.y-y)*uy
        heading_error = math.remainder(pose.h-straight.heading_deg, 360.)
        heading_projection = math.cos(math.radians(heading_error))
        # Measure the ramp from the scanner crossing the outgoing gate plane.
        lidar_along = along + LIDAR_FROM_AXLE_M*heading_projection
        if on_arc and lidar_along <= 0.:
            return exit_cap
        result['obstacle_straight_early_exit'] = on_arc
        previous = self.nav._previous_section(straight_section, self.direction)
        _, entry_cap, _ = self.corner_transition(previous, decisions)
        if on_arc:
            _, exit_cap, _ = self.corner_transition(straight_section, decisions)
        launch = math.sqrt(entry_cap**2 + 2*GATE_ACCEL_MPS2*max(0., lidar_along))
        front = FRONT_FROM_AXLE_M*max(0., heading_projection)
        arrival = brake_cap(exit_cap, straight.length_m-along-front, GATE_BRAKE_RESERVE_M, GATE_BRAKE_MPS2)
        return min(STRAIGHT_MPS, launch, arrival)

    def qualify_crossings(self, route_s, healthy):
        previous, self.previous_s = self.previous_s, route_s if healthy else None
        if previous is None or self.previous_s is None:
            return 0.
        advance = self.nav._forward_delta(previous, route_s)
        if not 0. < advance <= .18:
            return 0.
        self.crossed.update(key for key, s in self.gates.items() if 0. < self.nav._forward_delta(previous, s) <= advance)
        return advance

    def key(self, obstacle):
        along = self.nav._slot_along_m(obstacle)
        return obstacle['section'], self.nav._gate_index_from_along(along)

    def resolved_gates(self, resolved, pending, empty_gates=(), verified_empty_gates=()):
        occupied = {self.key(obstacle) for obstacle in resolved}
        supported = occupied | {self.key(obstacle) for obstacle in pending if obstacle.get('confirmed_occupancy')}
        complete = set(occupied)
        complete.update(set(verified_empty_gates) - occupied - {self.key(sign) for sign in pending})
        surprise = [self.key(sign) for sign in resolved if sign.get('sign_height_mm') in (50, 150)]
        if len(surprise) == 1 and surprise[0] in self.crossed:
            complete.update(key for key in empty_gates if key not in supported)
        if self.gate_observations and len(surprise) == 1:
            section, gate = surprise[0]
            first, _, last = self.nav._gate_order_for_section(section, self.direction)
            # At the last-gate observation stop the scanner is already past
            # the first gate, while the rear axle may still be just before it.
            if gate == first and (section, last) in empty_gates and (section, last) not in supported:
                complete.add((section, last))
        for section in self.nav.ORDER_CLOCK:
            seen = {idx for name, idx in supported if name == section}
            if seen == {1}:
                complete.update(((section, 0), (section, 2)))
            elif 1 in seen:
                # Contradictory confirmed gates cannot qualify a section.
                complete.difference_update((section, idx) for idx in seen)
            elif seen and 1 not in seen:
                complete.add((section, 1))
        return complete

    def gate_outline_gap(self, pose, gate):
        straight = self.straights[gate[0]]
        heading = math.radians(straight.heading_deg)
        nx, ny = math.cos(heading), math.sin(heading)
        along = self.nav.GATE_ALONGS_M[gate[1]]
        px, py = (along, straight.start_xy[1]) if gate[0] in ('bottom', 'top') else (straight.start_xy[0], along)
        yaw_error = math.radians(pose.h)-heading
        axial = math.cos(yaw_error)
        extent = max(FRONT_FROM_AXLE_M*axial, -REAR_FROM_AXLE_M*axial)
        extent += HALF_WIDTH_M*abs(math.sin(yaw_error))
        return (px-pose.x)*nx+(py-pose.y)*ny-extent

    def rolling_speed_ceiling(self, pose, gate, extra_reserve=0.):
        protected = (CLOSE_SIGN_NOSE_GAP_M + OBSERVATION_STOP_RESERVE_M
                     + ROLLING_OBSERVATION_POSE_RESERVE_M + extra_reserve)
        available = max(0., self.gate_outline_gap(pose, gate)-protected)
        decel = ROLLING_OBSERVATION_DECEL_MPS2
        reaction = ROLLING_OBSERVATION_REACTION_S
        return math.sqrt((decel*reaction)**2 + 2*decel*available)-decel*reaction

    def next_corner_rolling_ceiling(self, route_s, pose, complete, rolling_gates):
        ceiling = DISCOVERY_MPS
        for kind, plane_s, _, _, keys in self.observation_stops:
            if kind != 'corner':
                continue
            gate = keys[0]
            if gate not in rolling_gates or gate in complete or gate in self.crossed:
                continue
            distance = math.remainder(plane_s+OBSERVATION_OFFSET_M-LIDAR_FROM_AXLE_M-route_s,
                                      self.nav.REF_LAP_LENGTH_M)
            if .018 < distance <= ROLLING_PREVIEW_DISTANCE_M:
                # This cap only prepares the next observation. It never
                # supplies clearance or replaces the current gate's decision.
                speed = self.rolling_speed_ceiling(pose, gate, ROLLING_PREVIEW_RESERVE_M)
                ceiling = min(ceiling, max(OBSERVATION_MIN_ADVANCE_MPS, speed))
        return ceiling

    def caution(self, route_s, pose, resolved, pending, empty_gates=(), *, verified_empty_gates=(),
                now=None, healthy=True, rolling_pose=False):
        complete = self.resolved_gates(resolved, pending, empty_gates, verified_empty_gates)
        if self.gate_observations:
            roll = set()
            occupied = {self.key(sign) for sign in pending if sign.get('confirmed_occupancy')}
            if self.rolling_observation and healthy and rolling_pose:
                # LiDAR is clear at scan height. A short sign can still be
                # present, so this permits motion only inside a stop envelope.
                roll = set(empty_gates) - occupied
            cap, gate = self.gate_observation_cap(route_s, pose, complete, now, healthy, rolling_gates=roll)
            self.observation_trace = None
            hold_key = (gate, self.observation_reason) if gate is not None and cap <= .03 else None
            if gate is not None:
                self.observation_trace = dict(t=now, gate=gate, reason=self.observation_reason, cap_mps=cap,
                    speed_mps=math.hypot(pose.vx, pose.vy), ceiling_mps=self.rolling_speed_ceiling(pose, gate),
                    scan_plane_clear=gate in empty_gates, confirmed_occupancy=gate in occupied,
                    perception_healthy=healthy, rolling_pose_qualified=rolling_pose,
                    retained_gate=bool(self.rolling_gate and self.rolling_gate[1] == gate))
                if hold_key is not None and hold_key != self.observation_hold_key:
                    self.observation_hold_trace = self.observation_trace
            self.observation_hold_key = hold_key
            if self.rolling_preview and roll:
                preview = self.next_corner_rolling_ceiling(route_s, pose, complete, roll)
                if preview < cap:
                    self.observation_reason = 'discovery_rolling_preview'
                    return preview, gate
            return cap, gate
        forward = self.nav._forward_delta
        cap = DISCOVERY_MPS
        next_unresolved = None
        for key, gate_s in self.gates.items():
            distance = forward(route_s, gate_s)
            if key in complete or distance > 1.4:
                continue
            stop = self.preceding_stop[key]
            remaining = distance - forward(stop, gate_s)
            if key in self.corner_stop:
                (x,y), (nx,ny) = self.corner_stop[key]
                yaw = math.radians(pose.h)
                lidar_x = pose.x+LIDAR_FROM_AXLE_M*math.cos(yaw)
                lidar_y = pose.y+LIDAR_FROM_AXLE_M*math.sin(yaw)
                remaining = min(remaining, CORNER_LIDAR_ENTRY_M-(lidar_x-x)*nx-(lidar_y-y)*ny)
            approach = max(.10, brake_cap(0., remaining)) if remaining > .02 else 0.
            if distance <= CAUTION_DISTANCE_M:
                approach = min(approach, UNRESOLVED_MPS)
            if approach < cap:
                next_unresolved, cap = key, approach
        return cap, next_unresolved

    def gate_observation_cap(self, route_s, pose, complete, now, healthy, *, rolling_gates=()):
        lap = self.nav.REF_LAP_LENGTH_M
        yaw = math.radians(pose.h)
        hx, hy = math.cos(yaw), math.sin(yaw)
        if self.rolling_gate is not None and healthy and self.rolling_gate[1] in complete:
            self.rolling_gate = None
        candidates = []
        for kind, plane_s, (px, py), heading, keys in self.observation_stops:
            remaining_gates = [gate for gate in keys if gate not in complete
                               or (not healthy and (kind, gate) == self.rolling_gate)]
            recovering_exit = (kind == 'corner' and (kind, keys[0][0]) in self.observation_creep
                               and keys[0] in remaining_gates and self.gate_outline_gap(pose, keys[0]) >= 0.)
            remaining_gates = [gate for gate in remaining_gates if gate not in self.crossed
                               or (recovering_exit and gate == keys[0]) or (kind, gate) == self.rolling_gate]
            if not remaining_gates:
                continue
            delta = math.remainder(plane_s+OBSERVATION_OFFSET_M-LIDAR_FROM_AXLE_M-route_s, lap)
            retained = next((gate for gate in remaining_gates if (kind, gate) == self.rolling_gate), None)
            gate = retained if retained is not None else remaining_gates[0]
            to_gate = math.remainder(self.gates[gate]-route_s, lap)
            # Keep the checkpoint responsible for its unresolved gate through
            # the close approach, even after passing the observation plane.
            if retained is None and (delta > .58 or not (-.35 if recovering_exit else -.05) <= to_gate <= 1.90):
                continue
            nx, ny = math.cos(math.radians(heading)), math.sin(math.radians(heading))
            remaining = OBSERVATION_OFFSET_M - ((pose.x+LIDAR_FROM_AXLE_M*hx-px)*nx
                                               + (pose.y+LIDAR_FROM_AXLE_M*hy-py)*ny)
            # An active roll still owes this gate a decision after crossing
            # its original checkpoint in the reference projection.
            candidates.append((-lap if retained is not None else delta, kind, gate, remaining))
        if self.starting_gates:
            for gate in self.starting_gates:
                if gate in complete or gate in self.crossed:
                    continue
                delta = math.remainder(self.gates[gate]-route_s, lap)
                if -.06 <= delta <= 1.0:
                    candidates.append((delta-FRONT_FROM_AXLE_M-CLOSE_SIGN_NOSE_GAP_M,
                                       'bay_approach', gate, 0.))
                break
        if not candidates:
            self.observation_rest.clear()
            return DISCOVERY_MPS, None
        _, kind, gate, remaining = min(candidates)
        checkpoint = kind, gate[0]
        if (kind != 'bay_approach' and healthy and gate in rolling_gates
                and checkpoint not in self.observation_rest and checkpoint not in self.observation_creep):
            maximum = self.rolling_speed_ceiling(pose, gate)
            approach = math.sqrt(ROLLING_OBSERVATION_MPS**2
                                 + 2*OBSERVATION_DECEL_MPS2*max(0., remaining-OBSERVATION_RESERVE_M))
            speed = math.hypot(pose.vx, pose.vy)
            can_stop = speed <= maximum
            if maximum >= OBSERVATION_MIN_ADVANCE_MPS and can_stop:
                self.rolling_gate = kind, gate
                self.observation_reason = 'discovery_rolling_observation'
                return min(DISCOVERY_MPS, approach, maximum), gate
        if kind != 'bay_approach' and checkpoint not in self.observation_creep:
            if self.rolling_gate == (kind, gate):
                # Keep this gate past the reference checkpoint. Loss of
                # permission enters the normal hold and rest-checked creep.
                remaining = min(remaining, 0.)
            self.observation_reason = f'discovery_{kind}_observation'
            if remaining > .018 and checkpoint not in self.observation_rest:
                cap = math.sqrt(2*OBSERVATION_DECEL_MPS2*max(0., remaining-OBSERVATION_RESERVE_M))
                return min(DISCOVERY_MPS, max(OBSERVATION_MIN_ADVANCE_MPS, cap)), gate
            since = self.observation_rest.setdefault(checkpoint, None)
            still = math.hypot(pose.vx, pose.vy) <= .035 and abs(pose.vh) <= 8.
            if not still:
                self.observation_rest[checkpoint] = None
            elif since is None:
                self.observation_rest[checkpoint] = now
            elif now-since >= OBSERVATION_WAIT_S and healthy:
                self.observation_creep.add(checkpoint)
            if checkpoint not in self.observation_creep:
                return 0., gate
        # A timed observation can release a slow approach. The first
        # unresolved gate still needs enough space for a second stop.
        self.observation_reason = 'discovery_close_sign'
        if not healthy:
            return 0., gate
        first, _, _ = self.nav._gate_order_for_section(gate[0], self.direction)
        if kind == 'corner' and gate[1] == first:
            self.observation_exit_gate = gate
            # The reference station bends before the real gate. At an oblique
            # pose, use the leading body corner against the actual gate plane.
            remaining = self.gate_outline_gap(pose, gate)-CLOSE_SIGN_NOSE_GAP_M
            if remaining <= OBSERVATION_STOP_RESERVE_M:
                return 0., gate
            return UNKNOWN_EXIT_CREEP_MPS, gate
        straight = self.straights[gate[0]]
        nx, ny = math.cos(math.radians(straight.heading_deg)), math.sin(math.radians(straight.heading_deg))
        along = self.nav.GATE_ALONGS_M[gate[1]]
        px, py = (along, straight.start_xy[1]) if gate[0] in ('bottom', 'top') else (straight.start_xy[0], along)
        nose_x, nose_y = pose.x+FRONT_FROM_AXLE_M*hx, pose.y+FRONT_FROM_AXLE_M*hy
        remaining = min((px-nose_x)*nx+(py-nose_y)*ny-CLOSE_SIGN_NOSE_GAP_M,
                        math.remainder(self.gates[gate]-route_s, lap)-FRONT_FROM_AXLE_M-CLOSE_SIGN_NOSE_GAP_M)
        if remaining <= OBSERVATION_STOP_RESERVE_M:
            return 0., gate
        return min(OBSERVATION_CREEP_MPS,
                   max(OBSERVATION_MIN_ADVANCE_MPS,
                       math.sqrt(2*OBSERVATION_DECEL_MPS2*(remaining-.025)))), gate

    def apply(self, result, pose, resolved, pending, generation, healthy, *, navigating, empty_gates=(),
              verified_empty_gates=(),
              continuing=False, now=None, fast_straights=False):
        if not navigating or result.get('route_s_m') is None:
            self.previous_s = None
            self.previous_cap = None
            self.cautious_pass = None
            return
        route_s = result['route_s_m']
        valid = bool(result.get('pose_confidence_ok') and result.get('route_progress_mutations_allowed'))
        if generation != self.generation:
            self.crossed.clear()
            self.previous_s = None
            self.previous_cap = None
            self.generation = generation
            self.frozen = None
            self.observation_rest.clear()
            self.observation_creep.clear()
            self.rolling_gate = None
            self.starting_gates = None
            self.observation_hold_trace = self.observation_hold_key = None
        if self.gate_observations and self.starting_gates is None and valid:
            self.starting_gates = tuple(
                ('bottom', idx) for idx in self.nav._gate_order_for_section('bottom', self.direction)
                if result.get('section') == 'bottom'
                and .03 < self.nav._forward_delta(route_s, self.gates['bottom', idx]) <= 1.)
        advance = self.qualify_crossings(route_s, valid and (healthy or continuing))
        if self.frozen is None and healthy and valid and result.get('full_gate_lock') and self.crossed == self.gates.keys():
            self.frozen = tuple(resolved)
        if self.gate_observations and self.frozen is None and valid and healthy:
            result['obstacle_discovery_min_advance_mps'] = OBSERVATION_MIN_ADVANCE_MPS

        gate_trial = fast_straights and self.frozen is not None
        curve_cap = STRAIGHT_MPS if gate_trial else path_speed_cap(
            result.get('path', ()), self.direction, join_corner_limits=self.frozen is not None)
        if not gate_trial and self.direction == 'CLOCK' and result.get('primitive') == 'top_left_arc':
            curve_cap = min(curve_cap, 1.00)
        self.observation_reason = ''
        self.observation_exit_gate = None
        limit, gate = ((STRAIGHT_MPS, None) if self.frozen is not None
                       else self.caution(route_s, pose, resolved, pending, empty_gates,
                                         verified_empty_gates=verified_empty_gates,
                                         now=getattr(pose, 't', 0.) if now is None else now, healthy=healthy,
                                         rolling_pose=valid and not result.get('blocked') and not result.get('hold')))
        if gate_trial:
            result['obstacle_gate_speed_trial'] = True
            if valid and not result.get('hold'):
                # The parking controller applies the lane-stop ramp to this
                # limit once the final approach is in view.
                limit = self.gate_speed_cap(result, pose)
            else:
                limit = DISCOVERY_MPS
        if not self.gate_observations and gate is not None and limit <= .12:
            self.cautious_pass = gate
        if self.cautious_pass is not None:
            if self.cautious_pass in self.crossed:
                self.cautious_pass = None
            else:
                # Late evidence may change the lane after we have reached the
                # ordinary turn-in point. Finish that approach slowly.
                limit = min(limit, .38)
        cap = min(limit, curve_cap)
        if self.previous_cap is not None:
            accel = GATE_ACCEL_MPS2 if gate_trial else ACCEL_MPS2
            launch_speed = OBSERVATION_MIN_ADVANCE_MPS if self.gate_observations else .12
            cap = min(cap, math.sqrt(max(launch_speed, self.previous_cap)**2+2*accel*advance))
        self.previous_cap = cap
        if gate is not None:
            result['discovery_unresolved_gate'] = gate
        if self.frozen is None and (self.observation_trace is not None or self.observation_hold_trace is not None):
            result['discovery_observation_trace'] = dict(current=self.observation_trace,
                                                         last_hold=self.observation_hold_trace)
        if self.observation_reason in ('discovery_rolling_observation', 'discovery_rolling_preview'):
            result['discovery_rolling_observation'] = True
        if valid and healthy and self.observation_exit_gate is not None and not result.get('hold') and not result.get('blocked'):
            result['discovery_exit_gate'] = self.observation_exit_gate
            result['discovery_exit_reverse_requested'] = limit <= .03
        base_cap = result.get('speed_cap_mps', 0.)
        use_gate_profile = (gate_trial and valid and not result.get('hold') and base_cap >= DISCOVERY_MPS
                            and result.get('speed_reason') == 'full_gate_lock')
        if limit <= .03 and gate is not None and not result.get('hold'):
            reason = self.observation_reason or 'discovery_gate_unresolved'
            result.update(hold=True, hold_reason=reason, speed_cap_mps=0., speed_reason=reason)
        elif use_gate_profile:
            result.update(speed_cap_mps=cap, obstacle_straight_accel=cap > DISCOVERY_MPS)
        elif cap < base_cap:
            reason = self.observation_reason or ('discovery_approach' if gate is not None else 'route_speed_profile')
            result.update(speed_cap_mps=cap, speed_reason=reason)
