"""Pass qualified onboard sign decisions to the competition route planner."""

from contextlib import contextmanager
from collections import deque
import json
import math
import time
from types import SimpleNamespace

from depth_seat_clearance import FLOOR_PLACEMENT_MASK
from discovery_speed_profile import DISCOVERY_MPS, WIDE_CORNER_LAYOUT, DiscoverySpeedProfile, LockedCornerGeometry
from shadow_transport import Mailbox


MAILBOX_NAME = 'navigation_signs'
MAILBOX_SIZE = 8192
HEARTBEAT_S = .050
MAX_INPUT_AGE_S = .300
SNAPSHOT_CONTINUATION_S = .300
RECORD_ONLY = 'discovery-route-generation.txt'


class SignPublisher:
    """Keep sign decisions through a lap reset and publish complete snapshots."""

    def __init__(self, mailbox):
        self.mailbox = mailbox
        self.signs = {}
        self.pending_lidar = set()
        self.lidar_colours = {}
        self.clear_runs = {}
        self.clear_slots = set()
        self.depth_clear_runs = {}
        self.depth_clear_slots = set()
        self.rgb_clear_runs = {}
        self.rgb_clear_slots = set()
        self.partial_depth = {}
        self.raised_depth = {}
        self.frames = {}
        self.generation = None
        self.version = 0
        self.sent_version = -1
        self.last_send = -math.inf

    def sensor(self, source, now, generation=None):
        if source == 'accepted_lidar' and generation != self.generation:
            if self.generation is not None:
                self.signs.clear()
                self.pending_lidar.clear()
                self.lidar_colours.clear()
                self.clear_runs.clear()
                self.clear_slots.clear()
                self.depth_clear_runs.clear()
                self.depth_clear_slots.clear()
                self.rgb_clear_runs.clear()
                self.rgb_clear_slots.clear()
                self.partial_depth.clear()
                self.raised_depth.clear()
                self.frames.clear()
                self.version += 1
            self.generation = generation
        self.frames[source] = now

    def observe(self, slot_id, event, now):
        if not slot_id or self.generation is None:
            return
        current = self.signs.get(slot_id)
        if event.get('reset'):
            if current == [None, None]:
                del self.signs[slot_id]
                self.pending_lidar.discard(slot_id)
                self.lidar_colours.pop(slot_id, None)
                self.version += 1
                self.flush(now)
            return
        if not event.get('presence'):
            return
        depth_revoked = slot_id in self.depth_clear_slots or slot_id in self.rgb_clear_slots
        self.depth_clear_slots.discard(slot_id)
        self.depth_clear_runs.pop(slot_id, None)
        self.rgb_clear_slots.discard(slot_id)
        self.rgb_clear_runs.pop(slot_id, None)
        colour, height = event.get('colour'), event.get('height')
        lidar = bool(event.get('lidar_confirmed'))
        previous_colour = self.lidar_colours.get(slot_id)
        if event.get('slot') and lidar and colour in ('red', 'green'):
            self.lidar_colours[slot_id] = colour
        elif not lidar:
            self.lidar_colours.pop(slot_id, None)
        colour_changed = previous_colour != self.lidar_colours.get(slot_id)
        if current is not None and current[1] == 50 and lidar:
            # Repeated scan-plane presence contradicts the short sign used to
            # permit empty-gate inference. Requalify it before using it again.
            del self.signs[slot_id]
            current = None
        complete = (event.get('slot') and colour in ('red', 'green') and height in (50, 100, 150)
                    and lidar == (height > 50))
        if complete:
            candidate = [colour, height]
        elif current in (None, [None, None]) and (event.get('slot') or lidar):
            candidate = [None, None]
        else:
            if colour_changed or depth_revoked:
                self.version += 1
                self.flush(now)
            return
        confirmed_pending = not complete and lidar
        if current != candidate or confirmed_pending != (slot_id in self.pending_lidar) or colour_changed or depth_revoked:
            self.signs[slot_id] = candidate
            if confirmed_pending:
                self.pending_lidar.add(slot_id)
            else:
                self.pending_lidar.discard(slot_id)
            self.version += 1
            self.flush(now)

    def sightlines(self, targets, active, hits, clear, now):
        before = self.clear_slots.copy(), self.depth_clear_slots.copy(), self.rgb_clear_slots.copy()
        for index in active:
            slot = targets[index]
            if index in hits:
                self.clear_slots.discard(slot)
                self.depth_clear_slots.discard(slot)
                self.depth_clear_runs.pop(slot, None)
                self.rgb_clear_slots.discard(slot)
                self.rgb_clear_runs.pop(slot, None)
                self.partial_depth.pop(slot, None)
            if index not in clear or index in hits:
                self.clear_runs.pop(slot, None)
                continue
            count, first, last = self.clear_runs.get(slot, (0, now, now))
            if now-last > .14:
                count, first = 0, now
            self.clear_runs[slot] = count+1, first, now
            if count >= 2 and now-first >= .09:
                self.clear_slots.add(slot)
        if before != (self.clear_slots, self.depth_clear_slots, self.rgb_clear_slots):
            self.version += 1
            self.flush(now)

    def depth_recheck_allowed(self, slot):
        return (slot in self.clear_slots and slot not in self.pending_lidar
                and self.signs.get(slot, [None, None]) == [None, None])

    def depth_sightline(self, slot, through, foreground, now):
        if self.generation is None:
            return
        before = slot in self.depth_clear_slots
        last_block, supports = self.depth_clear_runs.get(slot, (-math.inf, ()))
        if foreground >= 3:
            self.depth_clear_runs[slot] = now, ()
            self.depth_clear_slots.discard(slot)
        elif through >= 2 and self.depth_recheck_allowed(slot):
            supports = tuple(t for t in supports if 0 < now-t <= .24) + (now,)
            self.depth_clear_runs[slot] = last_block, supports
            if (len(supports) >= 3 and now-supports[0] >= .08 and supports[0]-last_block > .035):
                # Retire a depth-only hypothesis only after measured rays
                # through the seat agree on multiple fresh frames.
                self.signs.pop(slot, None)
                self.depth_clear_slots.add(slot)
        if before != (slot in self.depth_clear_slots):
            self.version += 1
            self.flush(now)

    def short_depth_corroboration(self, slot, partial, raised, now):
        if raised:
            self.raised_depth[slot] = now
            self.partial_depth.pop(slot, None)
            self.short_rgb_vote(slot, -1, now)
        elif partial:
            self.partial_depth[slot] = now

    def short_rgb_vote(self, slot, support, now):
        before = slot in self.rgb_clear_slots
        if support < 0:
            self.rgb_clear_runs.pop(slot, None)
            self.rgb_clear_slots.discard(slot)
        elif (support and self.depth_recheck_allowed(slot) and slot not in self.depth_clear_slots
                and 0 <= now-self.clear_runs.get(slot, (0, 0, -math.inf))[2] <= .15
                and now-self.raised_depth.get(slot, -math.inf) >= .16
                and (support == 2 or 0 <= now-self.partial_depth.get(slot, -math.inf) <= .15)):
            recent = tuple(t for t in self.rgb_clear_runs.get(slot, ()) if 0 < now-t <= .28) + (now,)
            self.rgb_clear_runs[slot] = recent
            if len(recent) >= 3 and now-recent[0] >= .10:
                self.signs.pop(slot, None)
                self.rgb_clear_slots.add(slot)
        if before != (slot in self.rgb_clear_slots):
            self.version += 1
            self.flush(now)

    def flush(self, now):
        if self.version == self.sent_version and now-self.last_send < HEARTBEAT_S:
            return
        metadata = dict(version=self.version, generation=self.generation, created=now,
                        frame_times=self.frames, signs=self.signs, pending_lidar=sorted(self.pending_lidar),
                        clear_slots=sorted(self.clear_slots), depth_clear_slots=sorted(self.depth_clearance()),
                        rgb_clear_slots=sorted(self.rgb_clear_slots),
                        lidar_colours=self.lidar_colours)
        if self.mailbox.put(metadata, ()):
            self.last_send = now
            self.sent_version = self.version

    def depth_clearance(self):
        return self.depth_clear_slots


class FloorClearancePublisher(SignPublisher):
    """Add repeated measured floor as an independent empty-seat witness."""

    def __init__(self, mailbox):
        super().__init__(mailbox)
        self.floor_samples = {}
        self.floor_verified = set()

    def sensor(self, source, now, generation=None):
        if source == 'accepted_lidar' and generation != self.generation:
            self.floor_samples.clear()
            self.floor_verified.clear()
        super().sensor(source, now, generation)

    def depth_clearance(self):
        return super().depth_clearance() | self.floor_verified

    def _revoke_floor(self, slot):
        self.floor_samples.pop(slot, None)
        if slot in self.floor_verified:
            self.floor_verified.remove(slot)
            self.version += 1
            return True
        return False

    def observe(self, slot_id, event, now):
        revoked = event.get('presence') and self._revoke_floor(slot_id)
        super().observe(slot_id, event, now)
        if revoked:
            self.flush(now)

    def sightlines(self, targets, active, hits, clear, now):
        revoked = False
        for index in hits:
            revoked |= self._revoke_floor(targets[index])
        super().sightlines(targets, active, hits, clear, now)
        if revoked:
            self.flush(now)

    def short_rgb_vote(self, slot, support, now):
        revoked = support < 0 and self._revoke_floor(slot)
        super().short_rgb_vote(slot, support, now)
        if revoked:
            self.flush(now)

    def measured_floor(self, slot, mask, now):
        last_clear = self.clear_runs.get(slot, (0, 0, -math.inf))[2]
        if not mask or not self.depth_recheck_allowed(slot) or not 0 <= now-last_clear <= .15:
            return
        recent = [(stamp, support) for stamp, support in self.floor_samples.get(slot, ())
                  if 0 < now-stamp <= .28]
        recent.append((now, mask))
        self.floor_samples[slot] = recent
        if len(recent) < 3 or now-recent[0][0] < .08 or slot in self.floor_verified:
            return
        seen = repeated = 0
        for _, support in recent:
            repeated |= seen & support
            seen |= support
        if repeated == FLOOR_PLACEMENT_MASK:
            self.floor_verified.add(slot)
            self.version += 1
            self.flush(now)


class SignConsumer:
    def __init__(self, mailbox, slots, navigation, sign_for_navigation, direction='CLOCK'):
        self.mailbox = mailbox
        self.navigation = navigation
        self.slots = {slot['id']: slot for slot in slots}
        self.sign_for_navigation = sign_for_navigation
        self.direction = direction
        self.sequence = 0
        self.version = None
        self.generation = None
        self.payload = None
        self.resolved = ()
        self.pending = ()
        self.empty_gates = frozenset()
        self.verified_empty_gates = frozenset()
        self.failure = ''

    def sample(self, now, args, *, expected_generation=None, require_depth=True):
        self.failure = ''
        try:
            row = self.mailbox.take(self.sequence, hint=True)
        except (OSError, ValueError):
            self.failure = 'mailbox_unavailable'
            return False
        if row is not None:
            self.sequence, self.payload, _ = row
        payload = self.payload
        if expected_generation is not None and (not payload or payload['generation'] != expected_generation):
            self.failure = 'sign_generation_unavailable'
            self.resolved, self.pending = (), ()
            self.empty_gates = frozenset()
            self.verified_empty_gates = frozenset()
            self.version = self.generation = None
            return False
        if payload and payload['generation'] != self.generation:
            self.resolved, self.pending = (), ()
            self.empty_gates = frozenset()
            self.verified_empty_gates = frozenset()
            self.generation = payload['generation']
        if not payload or not payload['generation'] or not 0 <= now-payload['created'] <= MAX_INPUT_AGE_S:
            self.failure = 'sign_heartbeat_unavailable'
            return False
        frames = payload['frame_times']
        stale = [source for source in ('accepted_lidar', 'rgb')
                 if not 0 <= now-frames.get(source, -math.inf) <= MAX_INPUT_AGE_S]
        if require_depth and not any(
                0 <= now-frames.get(side, -math.inf) <= MAX_INPUT_AGE_S for side in ('left', 'right')):
            stale.append('depth')
        if stale:
            self.failure = 'stale_' + '_'.join(stale)
            return False
        version = payload['generation'], payload['version']
        if version != self.version:
            self._update(payload['signs'], args, payload.get('pending_lidar', ()))
            legal = {}
            clear_slots = set(payload.get('clear_slots', ()))
            for slot in self.slots.values():
                if self.navigation._start_section_obstacle_slot_allowed(slot, self.direction, args):
                    key = slot['section'], self.navigation._gate_index_from_along(self.navigation._slot_along_m(slot))
                    legal.setdefault(key, set()).add(slot['id'])
            self.empty_gates = frozenset(key for key, slots in legal.items() if slots <= clear_slots)
            verified = clear_slots.intersection(set(payload.get('depth_clear_slots', ())) |
                                                 set(payload.get('rgb_clear_slots', ())))
            self.verified_empty_gates = frozenset(key for key, slots in legal.items() if slots <= verified)
            self.version = version
        return True

    def _update(self, signs, args, pending_lidar):
        direction = self.direction
        resolved = []
        pending = []
        gates = {}
        for slot_id, (colour, height) in signs.items():
            slot = self.slots.get(slot_id)
            if slot is None or not self.navigation._start_section_obstacle_slot_allowed(slot, direction, args):
                continue
            along = self.navigation._slot_along_m(slot)
            gate = slot['section'], self.navigation._gate_index_from_along(along)
            gates.setdefault(gate, []).append((slot, colour, height))
        for group in gates.values():
            qualified = [item for item in group if item[1] is not None]
            supported = {slot['id'] for slot, colour, _ in group
                         if colour is not None or slot['id'] in pending_lidar}
            if len(qualified) != 1 or len(supported) > 1:
                pending.extend(dict(self.navigation._project_slot(slot, direction),
                                    confirmed_occupancy=slot['id'] in supported) for slot, _, _ in group)
                continue
            slot, colour, height = qualified[0]
            resolved.append(self.qualified_sign(slot, colour, height, 'onboard_perception'))
        self.resolved, self.pending = tuple(resolved), tuple(pending)

    def qualified_sign(self, slot, colour, height, evidence):
        observed = dict(slot, known=True, current=True, color=colour.upper(), known_color=colour.upper(),
                        known_color_confidence=1.0, color_trusted=True, color_trust_reason=evidence)
        return self.sign_for_navigation(observed, height, True)

    def unresolved_ahead(self, route_s):
        if route_s is None:
            return None
        return next((item['id'] for item in self.pending
                     if self.navigation._forward_delta(route_s, item['s_m']) <= .60), None)


class CompetitionObstaclePlan:
    """Mission-side handoff between live discovery and the frozen route."""

    def __init__(self, mailbox, slots, direction, on_lock, *, rolling_observation=False, rolling_preview=False):
        from robot_core import navigation_global as navigation
        from robot_core.international_rules import sign_for_navigation

        self.consumer = SignConsumer(mailbox, slots, navigation, sign_for_navigation, direction)
        self.profile = DiscoverySpeedProfile(navigation, direction, gate_observations=True,
                                             rolling_observation=rolling_observation, rolling_preview=rolling_preview)
        self.on_lock = on_lock
        self.generation = None
        self.signs = ()
        self.healthy = False
        self.last_good_s = -math.inf
        self.last_good_generation = None
        self.clear_gates = frozenset()
        self.verified_empty_gates = frozenset()
        self.inferred_departure_sign = None
        self.departure_gate_pending = False
        self.departure_corridor_clear = False

    def sample(self, generation, now, args, *, bay_departure=False):
        if self.profile.frozen is not None:
            self.healthy = self.generation == generation
            self.signs = self.profile.frozen if self.healthy else ()
            return self.signs, self.healthy
        if self.generation != generation:
            self.inferred_departure_sign = None
        self.generation = generation
        self.healthy = self.consumer.sample(now, args, expected_generation=generation,
                                            require_depth=not bay_departure)
        self.signs = self.consumer.resolved
        if self.healthy:
            if self.inferred_departure_sign is not None:
                sign = self.inferred_departure_sign
                self.signs = tuple(current for current in self.signs if current['id'] != sign['id']) + (sign,)
            if not bay_departure:
                self.last_good_s = now
                self.last_good_generation = generation
            self.clear_gates = self.consumer.empty_gates
            self.verified_empty_gates = self.consumer.verified_empty_gates
        return self.signs, self.healthy

    def continuation_ready(self, generation, now):
        # A recent, same-generation plan may approach the next unresolved
        # gate using its braking envelope. Losing the seed invalidates it.
        return (self.last_good_generation == generation == self.consumer.generation
                and 0 <= now-self.last_good_s <= SNAPSHOT_CONTINUATION_S)

    def apply(self, result, pose, *, navigating, continuing=False, now=None, fast_straights=False):
        if not self.healthy and not continuing:
            return
        locked = self.profile.frozen is not None
        self.profile.apply(result, pose, self.signs, self.consumer.pending,
                           self.generation, self.healthy, navigating=navigating, empty_gates=self.clear_gates,
                           verified_empty_gates=self.verified_empty_gates,
                           continuing=continuing, now=now, fast_straights=fast_straights)
        if not locked and self.profile.frozen is not None:
            self.on_lock(self.generation)

    def first_departure_sign(self, axle_x):
        direction = self.consumer.direction
        nav = self.profile.nav
        complete = self.profile.resolved_gates(self.signs, self.consumer.pending)
        by_gate = {self.profile.key(sign): sign for sign in self.signs}
        pending = {self.profile.key(sign): sign for sign in self.consumer.pending if sign.get('confirmed_occupancy')}
        supported_gates = by_gate.keys() | pending.keys()
        if ('bottom', 1) in supported_gates and supported_gates.intersection((('bottom', 0), ('bottom', 2))):
            self.departure_gate_pending = True
            self.departure_corridor_clear = False
            return None
        colours = (self.consumer.payload or {}).get('lidar_colours', {})
        sense = -1. if direction == 'CLOCK' else 1.
        first_ahead = True
        self.departure_gate_pending = self.departure_corridor_clear = False
        for gate in nav._gate_order_for_section('bottom', direction):
            if (nav.GATE_ALONGS_M[gate]-axle_x)*sense <= .01:
                continue
            key = 'bottom', gate
            sign = by_gate.get(key)
            if sign is None or sign.get('sign_height_mm') != 100:
                supported = sign or pending.get(key)
                slot_id = supported['id'] if supported is not None else None
                sign = None
                if self.healthy and slot_id in colours:
                    # The Surprise Rule excludes the first encountered sign.
                    # Reach this gate only after every earlier gate is clear.
                    sign = self.consumer.qualified_sign(self.consumer.slots[slot_id], colours[slot_id], 100,
                                                       'first_departure_sign')
                    self.inferred_departure_sign = sign
                    self.signs = tuple(current for current in self.signs if current['id'] != slot_id) + (sign,)
            if sign is not None:
                lane_name, _ = nav._lane_name_for_obstacle(nav._slot_geometry(sign, direction), direction, None)
                _, lane, _ = nav._normalize_start_section_lane('bottom', lane_name, nav.LANE_VALUES_M[lane_name])
                return dict(sign, departure_lane_m=lane, departure_at_first_gate=first_ahead)
            if key in supported_gates or (key not in complete and key not in self.clear_gates):
                self.departure_gate_pending = first_ahead
                return None
            first_ahead = False
        self.departure_corridor_clear = True
        return None


@contextmanager
def control_route(perception, directory, report, *, clock=time.monotonic, fast_laps=False, top_left_pose_lead=False):
    if top_left_pose_lead and not fast_laps:
        raise ValueError("Top-left steering comparison requires the locked fast-lap route")
    from robot_core import navigation_global as navigation
    from robot_core.international_rules import sign_for_navigation

    build = perception.build_navigation_debug
    initial_speed = navigation._obstacle_mode_speed_policy
    original_curve_cap = navigation._curvature_preview_speed_cap
    parking = perception.SharedTelemetry._update_competition_parking_locked
    channel = Mailbox(directory, MAILBOX_NAME, capacity=MAILBOX_SIZE)
    speed_profile = DiscoverySpeedProfile(navigation, 'CLOCK') if fast_laps else None
    corner_geometry = LockedCornerGeometry(navigation) if fast_laps else None
    capture_only = directory/RECORD_ONLY
    consumer = None
    samples = deque(maxlen=2048)
    last = None
    recorded_generation = None
    geometry_signs = None

    def live_navigation(pose, lidar, obstacles, args):
        nonlocal consumer, last, recorded_generation, geometry_signs
        if consumer is None:
            if obstacles or args.resume_obstacles or args.navigation_direction != 'clock':
                raise ValueError('The live route starts without supplied signs on the clockwise survey')
            consumer = SignConsumer(channel, perception.obstacle_slots(args), navigation, sign_for_navigation)
        healthy = consumer.sample(clock(), args)
        frozen = (speed_profile.frozen if speed_profile and speed_profile.generation == consumer.generation else None)
        if corner_geometry is not None and frozen is not geometry_signs:
            geometry_signs = frozen
            corner_geometry.enabled = (frozen is not None and
                frozenset((s['id'],s['color'],s['sign_height_mm']) for s in frozen) == WIDE_CORNER_LAYOUT)
        # The pose owner still qualifies motion during a perception pause.
        # Preserve the route's progress as the robot brakes and resumes.
        result = build(pose, lidar, frozen if frozen is not None else consumer.resolved, args)
        if corner_geometry is not None:
            result['wide_corner_geometry'] = corner_geometry.active
        navigating = getattr(args, 'navigation_race_phase', '') == 'navigation'
        if speed_profile is not None:
            speed_profile.apply(result, pose, consumer.resolved, consumer.pending, consumer.generation, healthy,
                                navigating=navigating)
            if frozen is None and speed_profile.frozen is not None and consumer.generation is not None:
                staged = capture_only.with_suffix('.next')
                staged.write_text(str(consumer.generation), encoding='ascii')
                staged.replace(capture_only)
                recorded_generation = consumer.generation
            elif frozen is None and speed_profile.frozen is None and recorded_generation is not None:
                capture_only.unlink(missing_ok=True)
                recorded_generation = None
        pending = consumer.unresolved_ahead(result.get('route_s_m')) if healthy and not fast_laps else None
        issue = 'onboard_perception_unavailable' if not healthy else 'onboard_sign_pending' if pending else ''
        if issue and frozen is None and navigating and not result.get('hold'):
            result.update(hold=True, hold_reason=issue, speed_cap_mps=0., speed_reason=issue)
        lead = (top_left_pose_lead and healthy and navigating and corner_geometry.active
                and result.get('local_connector_mode') == 'fixed_route' and result.get('primitive') == 'top_left_arc'
                and 0. < (result.get('speed_cap_mps') or 0.) <= 1.01
                and not result.get('hold') and not result.get('blocked'))
        if lead:
            result['steering_pose_lead_s'] = .05
        _frozen = speed_profile is not None and speed_profile.frozen is not None
        state = consumer.version, healthy, pending, result.get('hold_reason'), _frozen, lead
        if state != last:
            samples.append(dict(t=clock(), version=consumer.version, healthy=healthy, pending=pending,
                                hold=result.get('hold_reason'), signs=[row['id'] for row in consumer.resolved],
                                section=result.get('section'), discovery_complete=_frozen,
                                top_left_pose_lead=lead))
            last = state
        return result

    def live_parking(owner, pose, decision, args, now, motion=None):
        if consumer is not None:
            # Parking receives the same qualified positions as navigation.
            signs = speed_profile.frozen if speed_profile is not None else None
            args = SimpleNamespace(**{**vars(args), 'resume_obstacles': consumer.resolved if signs is None else signs})
        return parking(owner, pose, decision, args, now, motion)

    perception.build_navigation_debug = live_navigation
    perception.SharedTelemetry._update_competition_parking_locked = live_parking
    try:
        if fast_laps:
            def discovery_cruise(*args, **kwargs):
                _, _, status = initial_speed(*args, **kwargs)
                status.update(base_speed_mps=DISCOVERY_MPS, cap_reason='discovery_profile')
                return DISCOVERY_MPS, 'discovery_profile', status

            navigation._obstacle_mode_speed_policy = discovery_cruise
            navigation._curvature_preview_speed_cap = lambda *args: (None, {})
            navigation._get_cached_waypoints = corner_geometry.waypoints
            navigation._fixed_waypoint_segment = corner_geometry.segment
        yield
    finally:
        navigation._obstacle_mode_speed_policy = initial_speed
        navigation._curvature_preview_speed_cap = original_curve_cap
        if corner_geometry is not None:
            navigation._get_cached_waypoints = corner_geometry.base_waypoints
            navigation._fixed_waypoint_segment = corner_geometry.base_segment
        perception.build_navigation_debug = build
        perception.SharedTelemetry._update_competition_parking_locked = parking
        channel.close()
        report.write_text(json.dumps(list(samples))+'\n', encoding='utf-8')
