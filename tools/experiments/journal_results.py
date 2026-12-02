"""Recalculate the engineering journal's selected results from the included exports."""

from bisect import bisect_right
import csv
from collections import defaultdict
import hashlib
from itertools import groupby
import json
import math
from pathlib import Path
from statistics import median, quantiles
import struct


DATA = Path(__file__).resolve().parents[2] / 'docs/testing/data'
MANIFEST = 'journal-manifest.json'
EXPORTS = {
    'battery-controller-windows.json',
    'circle-v100.json',
    'competition-drivetrain-commissioning.json',
    'combined-obstacle-qualification.json',
    'control-timing.json', 'integrated-bay-departures.json',
    'corner-rehearsal-2026-11-24.json',
    'drivetrain-exposure.csv',
    'field-recording-load-2026-11-22.json',
    'floor-motion-steering-timing.json',
    'international-drivetrain-validation.json',
    'june-corner-transition.json', 'june-duty-speed-curve.csv', 'june-duty-sweep-segments.csv',
    'june-obstacle-runs.csv', 'lidar-wall-pairs.csv',
    'lidar-wall-pair-example.json', 'lidar-wall-response.json',
    'june-open-configurations.json', 'june-open-trajectories.csv', 'june-planner-coverage.json',
    'june-open-protection.json',
    'june-recovery-traces.json',
    'june-validation-configurations.json', 'obstacle-decision-june.json',
    'obstacle-field-completions.json',
    'obstacle-layout01-qualification.json', 'open-field-qualification.json',
    'open-layout-matching.csv', 'open-layout-matching.json', 'parallel-parking.json', 'parking-launch-v64.json',
    'obstacle-physical-rehearsals-2026-11-24.json', 'open-lidar-gyro-2026-11-24.json',
    'open-physical-trials.json',
    'otos-stationary-registers.json',
    'parking-translation-replay.json',
    'parking-settled-clearance.json',
    'parking-staging-v90.json',
    'physical-start-campaign.json',
    'pursuit-feedback-lead.json',
    'route-and-startup-checks.json',
    'sensor-recording-2026-11-24.json',
    'stationary-sensors-2026-11-23.json',
    'v98-open-route.json',
}
WALL_METHODS = ('rigid', 'onboard', 'reverse-time')
PARKING_EDGES = ('left', 'right', 'wall', 'mouth')
OPEN_METHODS = ('outer_only', 'fixed_nominal_inner', 'confirmed_inner')
JUNE_OBSTACLE_PHASES = ('development', 'integration', 'validation')
JUNE_CAMERA_CROP_PX = 1100
JUNE_CAMERA_CENTRE = (562, 544)
JUNE_CAMERA_RADII = (500, 504)


def read_json(name):
    return json.loads((DATA / name).read_bytes())


def read_csv(name):
    with (DATA / name).open(encoding='utf-8', newline='') as stream:
        return list(csv.DictReader(stream))


def parking_cohort_counts():
    campaigns = read_json('international-drivetrain-validation.json')['parking_cohort']['campaigns']
    cycles = [cycle for campaign in campaigns for cycle in campaign['cycles']]
    return sum(cycle['score'] == 'contained' for cycle in cycles), len(cycles), len(campaigns)


def verify_exports():
    hashes = read_json(MANIFEST)['sha256']
    files = {path.name for path in DATA.iterdir() if path.is_file()} - {MANIFEST}
    if hashes.keys() != EXPORTS or files != EXPORTS:
        raise ValueError('Journal exports differ from the expected file list')
    for name, expected in hashes.items():
        if hashlib.sha256((DATA / name).read_bytes()).hexdigest() != expected:
            raise ValueError(f'Journal data hash differs: {name}')


def p95(values):
    return quantiles(values, n=100, method='inclusive')[94]


def print_route_and_startup_comparisons(study):
    bay = study['bay_start']
    sweeps = bay['sweeps']
    windows = [sweep for sweep in sweeps if sweep['window_scans'] == bay['scan_count_for_decision']]
    recorded = sum(sweep['recorded_result'] is not None for sweep in windows)
    with_panels = sum(
        bool(result and result['mode'] == 'obstacle' and result['direction'] == 'COUNTER' and result['in_bay'])
        for result in (sweep['virtual_panels_result'] for sweep in windows)
    )
    near_each_panel = [median(counts) for counts in zip(
        *(sweep['recorded_return_counts_at_bay_ends'] for sweep in sweeps), strict=True
    )]
    print(f"30061 bay start: {len(sweeps)} sweeps, median panel returns {near_each_panel}, "
          f"{recorded}/{len(windows)} solutions on saved beams, {with_panels}/{len(windows)} with virtual panels")
    for variant, checks in bay['replay_without_preload'].items():
        locks = [row for row in checks['transitions'] if row['status'] == 'locked']
        print(f"  {variant}: {len(locks)} classifier locks, {checks['accepted_fits']} accepted fits, "
              f"mission started: {checks['mission_started']}")
    for name, result in study['late_green']['variants'].items():
        offsets = ', '.join(f'{1000 * value:+.1f}' for value in result['passing_offsets_m'])
        print(f"Late green, {name}: axle crossings {offsets} mm, "
              f"minimum body gap {1000 * result['min_sign_clearance_m']:.1f} mm, parked: {result['parked']}")
    offset_clearances = [1000 * case['min_sign_clearance_m'] for case in study['offset_cases']]
    print(f"Offset approaches: {len(offset_clearances)} cases, "
          f"{min(offset_clearances):.1f}-{max(offset_clearances):.1f} mm minimum modeled body gaps")
    june = study['june_reconstruction']
    print(f"June planner reconstruction: {sum(run['ticks'] for run in june)} decisions, "
          f"{sum(run['mismatches'] for run in june)} differences")


def control_timing_intervals(study):
    stationary = study['stationary_logging_v30']
    matched = {}
    for recorder, trial in stationary['trials'].items():
        matched[recorder] = {}
        for step, starts in trial['starts_ns_from_window_open'].items():
            gaps = [(after - before) / 1e6 for before, after in zip(starts, starts[1:])]
            if starts[0] < 0 or starts[-1] > stationary['window_ns'] or min(gaps) <= 0:
                raise ValueError(f'Invalid start times for {recorder} {step}')
            matched[recorder][step] = gaps

    physical = study['physical_parking_approach_v96']
    ticks, duties = zip(*physical['ticks'])
    if any(after <= before for before, after in zip(ticks, ticks[1:])):
        raise ValueError('Physical control tick times must increase')
    seen = set()
    write_lags = []
    for completed, duty_ns, _ in physical['motor_writes']:
        tick = bisect_right(ticks, completed) - 1
        if not 0 <= tick < len(ticks) - 1 or tick in seen:
            raise ValueError('Motor write has no unique control interval')
        expected = int((1 - duties[tick]) * physical['motor_period_ns'])
        if duty_ns != expected:
            raise ValueError('Motor write does not match its control tick')
        seen.add(tick)
        write_lags.append((completed - ticks[tick]) / 1e6)
    return matched, [(b - a) / 1e6 for a, b in zip(ticks, ticks[1:])], write_lags


def june_recovery_summary(study):
    for run in study['runs']:
        samples = [dict(zip(study['fields'], row, strict=True)) for row in run['samples']]
        hold, continuation = [list(rows) for _, rows in groupby(samples, key=lambda r: r['localization_hold_active'])]
        released = continuation[0]
        commands = [(reason, next(rows)['time_from_first_hold_s'])
                    for reason, rows in groupby(continuation, key=lambda r: r['cmd_reason'])]
        resume = next(t for reason, t in commands if reason == 'ok')
        brake_starts = [t for reason, t in commands if reason == 'collision_lidar_hard_brake']
        yield {
            'run': run['run'],
            'hold_s': released['time_from_first_hold_s'] - hold[0]['time_from_first_hold_s'],
            'release': released['localization_hold_release_reason'],
            'max_settled_scans': max(row['localization_hold_settled_count'] for row in hold),
            'first_brake_after_resume_s': brake_starts[0] - resume,
            'brake_episodes': len(brake_starts),
            'reverse_episodes': sum(reason == 'collision_recovery_reverse' for reason, _ in commands),
        }


def open_intervention_phase(sample):
    _, _, command, recovery_state, hold_active, _ = sample
    if hold_active:
        return 'Localisation hold'
    if command == 'collision_lidar_hard_brake':
        return 'LiDAR brake'
    if command == 'collision_recovery_reverse':
        return 'Reverse'
    if recovery_state == 'creep':
        return 'Creep'
    return None


def june_open_interventions(run):
    samples = run['samples']
    intervals = []
    index = 0
    for phase, window in groupby(samples, key=open_intervention_phase):
        first = index
        index += sum(1 for _ in window)
        if phase:
            intervals.append((phase, samples[first][0], samples[min(index, len(samples) - 1)][0]))
    return intervals


def pursuit_yaw_residual(samples):
    time, _, yaw = zip(*samples)
    mean_t = sum(time) / len(time)
    mean_yaw = sum(yaw) / len(yaw)
    slope = (sum((t - mean_t) * (y - mean_yaw) for t, y in zip(time, yaw))
             / sum((t - mean_t) ** 2 for t in time))
    return [y - mean_yaw - slope * (t - mean_t) for t, y in zip(time, yaw)]


def pursuit_lead_laps(study):
    def rms(values):
        return math.sqrt(sum(value ** 2 for value in values) / len(values))

    for lap in study['laps']:
        windows = {}
        for straight in lap['straights']:
            samples = straight['samples']
            commands = [row[1] for row in samples]
            windows[straight['side']] = (
                rms([new - old for old, new in zip(commands, commands[1:])]),
                rms(pursuit_yaw_residual(samples)),
            )
        yield {
            'lap': lap['lap'],
            'lead_ms': lap['prediction_ms'],
            'target_mps': lap['requested_speed_mps'],
            'speed_mps': median(row[4] for row in lap['optical'] if row[5] and row[4] is not None),
            'path_p95_mm': p95([row[3] for row in lap['optical']]),
            'typical_steering_step': median(v[0] for v in windows.values()),
            'typical_yaw_residual_deg_s': median(v[1] for v in windows.values()),
            'straight_windows': windows,
        }


def drivetrain():
    speeds_by_duty = defaultdict(lambda: defaultdict(list))
    for row in read_csv('june-duty-sweep-segments.csv'):
        duty = round(100 * float(row['duty']))
        speeds_by_duty[duty][row['source_class']].append(float(row['speed_median_mps']))

    samples = []
    for row in read_csv('june-duty-speed-curve.csv'):
        duty = round(float(row['duty_cycle_percent']))
        sources = speeds_by_duty[duty]
        direct = sources.get('full_battery_gap', []) + sources.get('full_battery_top', [])
        speed = median(direct or sources['low_battery_scaled'])
        if round(speed * 100, 3) != float(row['measured_speed_cm_s']):
            raise ValueError(f'June drivetrain summary mismatch at {duty}% duty')
        samples.append((duty, speed))

    # Report the first segment median above the near-zero readings.
    duty, onset = min(sample for sample in samples if sample[1] >= .01)
    return len(samples), duty, onset, max(speed for _, speed in samples)


def battery_window_summary(study):
    integral_threshold = study['integral_duty_limit'] - study['comparison_tolerance']
    output_threshold = study['applied_duty_limit'] - study['comparison_tolerance']
    for window in study['windows']:
        _, integral, applied = zip(*window['control_samples'])
        count = len(integral)
        yield {
            'packs': window['packs'],
            'target_mps': window['target_mps'],
            'repeat': window['repeat'],
            'speed_error_mps': window['optical_speed_mps'] - window['target_mps'],
            'samples': count,
            'integral_limit_percent': 100 * sum(abs(value) >= integral_threshold for value in integral) / count,
            'output_limit_percent': 100 * sum(value >= output_threshold for value in applied) / count,
            'applied_duty_median_percent': 100 * median(applied),
        }


def otos_stationary_trace(study):
    times, payloads = zip(*study['native_samples']['rows'])
    registers = [struct.unpack('<9h', bytes.fromhex(payload)) for payload in payloads]
    axes = []
    for axis in (0, 1):
        position = [(row[axis] - registers[0][axis]) * 10000 / 32768 for row in registers]
        velocity = [row[axis + 3] * 5000 / 32768 for row in registers]
        integrated = [0.0]
        for i in range(1, len(times)):
            mean_speed = (velocity[i - 1] + velocity[i]) / 2
            integrated.append(integrated[-1] + mean_speed * (times[i] - times[i - 1]))
        axes.append((position, velocity, integrated))
    return times, axes


def circle_speed_laps(study):
    control_by_lap = defaultdict(list)
    speed_by_lap = defaultdict(list)
    for _, lap, _, duty, interval, steady in study['control_samples']:
        control_by_lap[lap].append((duty, interval, steady))
    for _, lap, speed, steady_window in study['optical_samples']:
        if steady_window and speed is not None:
            speed_by_lap[lap].append(speed)

    threshold = study['near_full_duty_fraction']
    for lap in study['laps']:
        if not lap['completed']:
            continue
        control = control_by_lap[lap['lap']]
        speed = speed_by_lap[lap['lap']]
        steady_time = sum(interval for _, interval, steady in control if steady)
        near_full_time = sum(interval for duty, interval, steady in control if steady and duty >= threshold)
        yield (lap['lap'], lap['request_mps'], len(speed), median(speed),
               100 * median(duty for duty, _, _ in control), 100 * near_full_time / steady_time)


def parking_translation_terminal(study, shift_ms=0):
    for run in study['runs']:
        for window in run['terminal_windows']:
            if window['shift_ms'] != shift_ms:
                continue
            samples = window['samples']
            errors = [p95([math.hypot(*row[index + 1]) for row in samples])
                      for index, _ in enumerate(study['policy_order'])]
            yield (run['version'], window['cycle'], len(samples),
                   dict(zip(study['policy_order'], errors, strict=True)))


def parking_translation_faults(study):
    for run in study['runs']:
        for fault in run['faults']:
            peaks = [max(math.hypot(*sample) for sample in trace if sample is not None)
                     for trace in fault['samples']]
            yield dict(zip(study['policy_order'], peaks, strict=True))


def lidar_wall_holdouts(study):
    for name, fixture in study['holdouts'].items():
        rows = fixture['rows']
        common = [row for row in rows if row['straight_mm'] is not None and row['alternate_mm'] is not None]
        yield name, len(rows), len(common), (
            p95([row['straight_mm'] for row in common]),
            p95([row['alternate_mm'] for row in common]),
        )


def obstacle_finished(row):
    return int(row['laps']) >= 3 and row['parking_confirmed'] == '1'


def june_obstacle_phase_runs():
    phases = {phase: [] for phase in JUNE_OBSTACLE_PHASES}
    for row in read_csv('june-obstacle-runs.csv'):
        phases[row['phase']].append(row)
    return phases


def obstacle_median_driving_time(finished_runs):
    return median(float(row['ranking_time_s']) for row in finished_runs if row['ranking_time_s'])


def june_validation_configurations():
    record = read_json('june-validation-configurations.json')
    by_argv = {item['id']: item['profile'] for item in record['argument_lists']}
    by_run = {item['run_id']: by_argv[item['arguments']] for item in record['runs']}
    rows = [row for row in read_csv('june-obstacle-runs.csv') if row['phase'] == 'validation']
    if len(by_run) != len(record['runs']) or by_run.keys() != {row['run_id'] for row in rows}:
        raise ValueError('Launch manifests do not cover the June Obstacle validation set')
    profiles = {item['id']: [] for item in record['profiles']}
    for row in rows:
        profiles[by_run[row['run_id']]].append(row)
    return profiles


def june_open_mid_section_offsets():
    setup = read_json('june-open-configurations.json')
    distances = defaultdict(list)
    for sample in read_csv('june-open-trajectories.csv'):
        x, y = float(sample['x_m']), float(sample['y_m'])
        same_y = sample['section'] in ('bottom', 'top')
        longitudinal, normal = (x, y) if same_y else (y, x)
        if abs(longitudinal) <= setup['mid_section_half_width_m']:
            wall_offset = setup['outer_wall_coordinate_abs_m'] - abs(normal)
            distances[sample['layout'], sample['section'], int(sample['lap_completed'])].append(wall_offset)

    result = {}
    for run in setup['runs']:
        offsets = {}
        for side in run['sections']:
            name = side['section']
            total = side['wide_votes'] + side['narrow_votes']
            expected = 'unknown'
            if total >= 3 and side['wide_votes'] / total >= .70:
                expected = 'far'
            elif total >= 3 and side['narrow_votes'] / total >= .70:
                expected = 'close'
            expected_lane = 'inner_tight' if expected == 'far' else 'outer_pass'
            if expected != side['width_class'] or expected_lane != side['final_lane']:
                raise ValueError(f'Open width consensus and final lane disagree on {name}')
            offsets[name] = tuple(median(distances[run['layout'], name, lap]) for lap in (0, 1))
        result[run['layout']] = offsets
    return result


def opposing_walls():
    rows = read_csv('lidar-wall-pairs.csv')
    results = {}
    for method in WALL_METHODS:
        distances = [abs(float(row[f'{method}_separation_error_mm'])) for row in rows]
        angles = [abs(float(row[f'{method}_parallelism_error_deg'])) for row in rows]
        results[method] = p95(distances), p95(angles)
    return len(rows), len({row['run_id'] for row in rows}), results


def open_layouts():
    rows = read_csv('open-layout-matching.csv')
    results = {}
    for condition, flag in (('Nominal', '0'), ('Degraded', '1')):
        sweeps = [row for row in rows if row['degraded_scan'] == flag]
        policies = {}
        for method in OPEN_METHODS:
            column = f'{method}_error_mm'
            accepted = [float(row[column]) for row in sweeps if row[column] != '']
            rejected = len(sweeps) - len(accepted)
            over_limit = sum(error > 20 for error in accepted)
            policies[method] = rejected, over_limit, p95(accepted)
        results[condition] = len(sweeps), policies
    return results


def parking_launch():
    export = read_json('parking-launch-v64.json')
    criteria = export['measurement']
    distance = criteria['distance_threshold_m']
    speed = criteria['speed_threshold_mps']
    count = criteria['speed_samples']
    delays = defaultdict(list)
    for trial in export['cycles']:
        for stage, leg in trial['legs'].items():
            samples = leg['samples']
            delay = next(
                elapsed for i, (elapsed, displacement, _, _) in enumerate(samples[:len(samples) - count + 1])
                if displacement >= distance and all(row[2] > speed for row in samples[i:i + count])
            )
            delays[stage, trial['controller']].append(delay)
    return delays


def project_parking_outline(outline, rear_axle_pose):
    x, y, heading = rear_axle_pose
    cosine, sine = math.cos(heading), math.sin(heading)
    return [(x + cosine * forward - sine * lateral, y + sine * forward + cosine * lateral)
            for forward, lateral in outline]


def polygon_edges(points):
    return tuple(zip(points, points[1:] + points[:1]))


def closest_on_segment(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    squared_length = dx * dx + dy * dy
    if not squared_length:
        return start
    fraction = ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / squared_length
    fraction = min(1, max(0, fraction))
    return start[0] + fraction * dx, start[1] + fraction * dy


def segment_square_contact(start, end, half_width):
    """Clip the segment's parameter interval to the closed square."""
    first, last = 0., 1.
    for start_axis, end_axis in zip(start, end):
        change = end_axis - start_axis
        if change == 0:
            if abs(start_axis) > half_width:
                return None
            continue
        lo, hi = sorted(((-half_width - start_axis) / change, (half_width - start_axis) / change))
        first, last = max(first, lo), min(last, hi)
        if first > last:
            return None
    return tuple(a + first * (b - a) for a, b in zip(start, end))


def closest_body_island(outline, half_width):
    """Return the closest points on the body and island, including contact."""
    corners = [(-half_width, -half_width), (-half_width, half_width),
               (half_width, half_width), (half_width, -half_width)]
    edges = polygon_edges(outline)
    for start, end in edges:
        contact = segment_square_contact(start, end, half_width)
        if contact is not None:
            return contact, contact

    # After excluding edge intersections, a corner inside the outline means
    # the island is enclosed. Count crossings on a horizontal ray from it.
    x, y = corners[0]
    crossings = sum((a[1] > y) != (b[1] > y)
                    and x < a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
                    for a, b in edges)
    if crossings % 2:
        return corners[0], corners[0]

    near_body_vertices = (
        (point, tuple(min(half_width, max(-half_width, axis)) for axis in point))
        for point in outline
    )
    near_island_vertices = (
        (closest_on_segment(corner, a, b), corner) for corner in corners for a, b in edges
    )
    return min((*near_body_vertices, *near_island_vertices), key=lambda pair: math.dist(*pair))


def open_route_clearances(study, poses):
    inner, outer = study['inner_half_width_m'], study['outer_half_width_m']
    for pose in poses:
        outline = project_parking_outline(study['body_outline_m'], pose)
        inner_gap = math.dist(*closest_body_island(outline, inner))
        yield inner_gap, outer - max(abs(axis) for vertex in outline for axis in vertex)


def virtual_bay_margins(outline, pose, bay):
    xs, ys = zip(*project_parking_outline(outline, pose))
    return {
        'left': 1000 * (min(xs) - bay['left']),
        'right': 1000 * (bay['right'] - max(xs)),
        'wall': 1000 * (min(ys) - bay['wall']),
        'mouth': 1000 * (bay['mouth'] - max(ys)),
    }


def parking_endpoints(parks):
    bay = parks['bay_limits_m']
    target_x, target_y, _ = parks['target_pose_m_rad']
    outline = parks['body_outline']['vertices_m']
    results = []
    for row in parks['settled']:
        pose = row['camera_pose_m_rad']
        margins = virtual_bay_margins(outline, pose, bay)
        recorded = row['virtual_margins_mm']
        if any(not math.isclose(distance, recorded[name], abs_tol=1e-6)
               for name, distance in margins.items()):
            raise ValueError(f"Virtual bay margins differ for parking cycle {row['cycle']}")
        target_error_mm = 1000 * math.hypot(pose[0] - target_x, pose[1] - target_y)
        results.append((target_error_mm, margins))
    return results


def clockwise_parking():
    parks = read_json('parallel-parking.json')['parallel_parks']
    cycles = read_json('parking-staging-v90.json')['cycles']
    endpoints = []
    for cycle in cycles:
        optical = cycle['optical_parked']
        if optical is None:
            continue
        pose = optical['pose_xy_heading_rad']
        margin = virtual_bay_margins(parks['body_outline']['vertices_m'], pose, parks['bay_limits_m'])
        target_x, target_y = cycle['target_xy_m']
        distance = 1000 * math.hypot(pose[0] - target_x, pose[1] - target_y)
        if (not math.isclose(distance, optical['axle_target_error_mm'], abs_tol=1e-6) or
                any(not math.isclose(value, optical['margins_mm'][name], abs_tol=1e-6)
                    for name, value in margin.items())):
            raise ValueError(f"Clockwise optical results differ for cycle {cycle['cycle']}")
        endpoints.append((distance, margin['mouth']))
    return cycles, endpoints


def parked_clearance(study):
    if tuple(study['sideOrder']) != PARKING_EDGES:
        raise ValueError('Unexpected parking edge order')
    for campaign in study['campaigns']:
        outline = campaign['outlineM']
        bay = dict(zip(PARKING_EDGES, campaign['boundsM'], strict=True))
        rows = []
        for trial in campaign['trials']:
            if not trial['opticalFrames']:
                continue
            optical_pose, onboard_pose = trial['opticalPose'], trial['onboardPose']
            optical = virtual_bay_margins(outline, optical_pose, bay)
            onboard = virtual_bay_margins(outline, onboard_pose, bay)
            for edge, expected in zip(PARKING_EDGES, trial['reportedOpticalMarginsMm'], strict=True):
                if not math.isclose(optical[edge], expected, abs_tol=1e-6):
                    raise ValueError(f"Optical margin differs for {campaign['version']} cycle {trial['cycle']}, {edge}")
            difference = {edge: onboard[edge] - optical[edge] for edge in PARKING_EDGES}
            dx, dy = (1000 * (a - b) for a, b in zip(onboard_pose[:2], optical_pose[:2], strict=True))
            position = dict(zip(PARKING_EDGES, (dx, -dx, dy, -dy), strict=True))
            heading_effect = {edge: difference[edge] - position[edge] for edge in PARKING_EDGES}
            rows.append({'trial': trial, 'optical': optical, 'onboard': onboard, 'difference': difference,
                         'heading_effect': heading_effect})
        yield campaign, rows


def corner_transition_passes(study):
    ceiling = study['shape']['transition_ceiling_mps']
    for passage in study['passes']:
        samples = [dict(zip(study['fields'], row, strict=True)) for row in passage['samples']]
        active = [row for row in samples if row['corner_cap_active']]
        if (active[0]['relative_s'] != 0 or
                any(row['nav_speed_ceiling_mps'] != ceiling for row in active)):
            raise ValueError(f"Unexpected corner active window on lap {passage['lap']}")
        limited = next(row for row in active if row['speed_request_mps'] <= ceiling)
        peak = max(active, key=lambda row: abs(row['steering_request_deg']))
        yield passage, samples, active, limited, peak


def pillar_steering(run):
    lock = run['gate_lock']
    active = run['waypoint_active']
    elapsed = lock['time_s'] - active['time_s']
    if elapsed <= 0 or active['waypoint'] != lock['waypoint']:
        raise ValueError('Approach and lock must refer to the same waypoint, in that order')
    config = lock['lookahead_config']
    fraction = min(abs(lock['lookahead_forward_mps']) / config['saturation_mps'], 1.0)
    lookahead = config['minimum_m'] + fraction * (config['maximum_m'] - config['minimum_m'])
    if not math.isclose(lookahead, lock['lookahead_m'], abs_tol=1e-6):
        raise ValueError('Recorded lookahead differs from the configured speed scaling')
    return elapsed, lookahead


def steering_delivery(run):
    delivery = run['steering_delivery']
    settings = delivery['config']
    samples = delivery['samples']
    first = samples[0]
    applied_values = {first['applied_seq']: first['applied_norm']}
    last_sent = first['request_norm']
    last_write = first['time_s']
    desired_seq = first['queued_seq']
    lock_sample = None
    for index, row in enumerate(samples):
        request = row['request_deg'] / settings['max_steer_deg']
        if not math.isclose(request, row['request_norm'], abs_tol=1e-9):
            raise ValueError('Steering request and normalised command disagree')
        if index:
            due = (abs(request - last_sent) >= settings['write_deadband_norm'] or
                   row['time_s'] - last_write >= settings['write_keepalive_s'])
            if due != row['write_due']:
                raise ValueError(f"Steering submission disagrees at {row['time_s']} s")
            if due:
                last_sent, last_write = request, row['time_s']
                desired_seq += 1
        queued = max(-1.0, min(1.0, last_sent + settings['trim_norm']))
        if row['queued_seq'] != desired_seq or not math.isclose(queued, row['queued_norm'], abs_tol=1e-9):
            raise ValueError('Logged queue disagrees with the steering submission')
        applied_values[desired_seq] = queued
        applied = applied_values[row['applied_seq']]
        if not math.isclose(applied, row['applied_norm'], abs_tol=1e-9):
            raise ValueError('Logged applied steering differs from its submitted command')
        if (row['applied_seq'] < desired_seq) != row['pending']:
            raise ValueError('Steering pending flag differs from the two sequence counters')
        if row['time_s'] == run['gate_lock']['time_s']:
            lock_sample = row

    if lock_sample is None:
        raise ValueError('Gate lock is missing from the steering samples')
    pulse_us = settings['servo_neutral_us'] + settings['servo_half_span_us'] * lock_sample['applied_norm']
    return lock_sample, math.floor(pulse_us * 1000) / 1000


def pillar_camera_ring():
    centre_x, centre_y = JUNE_CAMERA_CENTRE
    min_radius, max_radius = JUNE_CAMERA_RADII
    ring = []
    for y in range(centre_y - max_radius, centre_y + max_radius + 1):
        for x in range(centre_x - max_radius, centre_x + max_radius + 1):
            dx, dy = x - centre_x, y - centre_y
            if min_radius ** 2 <= dx * dx + dy * dy <= max_radius ** 2:
                ring.append((x, y, (math.degrees(math.atan2(dy, dx)) - 90) % 360))
    return ring


def pillar_camera_sector(ring, angle, width):
    return [(x, y) for x, y, theta in ring if abs((theta - angle + 180) % 360 - 180) <= width / 2]


def pillar_camera_sectors(queries):
    # June mask geometry from cammanager.py, and bearing and width from perception.py.
    ring = pillar_camera_ring()
    low_support = 0
    other_after_filter = 0
    red_strength_rejected = 0
    for query in queries:
        angle = (query['lidar_bearing_deg'] + 178.4) % 360
        difference = (angle - query['camera_ring_deg'] + 180) % 360 - 180
        if abs(difference) > 1e-5:
            raise ValueError(f"Camera bearing differs for {query['measurement_id']}")
        width = min(10.0, max(1.2, 2.22 / max(query['distance_m'], 0.05)))
        if not math.isclose(width, query['sector_width_deg'], abs_tol=2e-6):
            raise ValueError(f"Camera sector width differs for {query['measurement_id']}")
        count = len(pillar_camera_sector(ring, angle, query['sector_width_deg']))
        if count != query['sector_pixels']:
            raise ValueError(f"Camera sector pixel count differs for {query['measurement_id']}")
        minimum = max(4, min(25, math.ceil(count / 4)))
        if query['valid_pixels'] < minimum:
            low_support += 1
        elif query['classifier_label'] == 'OTHER':
            other_after_filter += 1
            red_strength_rejected += query['red_strength_rejected']
    return low_support, other_after_filter, red_strength_rejected


def report_integrated_departures(study):
    for run in study['runs']:
        events = run['events_s']
        start_hold, last_hold = run['alignment_hold_interval_s']
        label = run['run'].rsplit('-', 1)[-1]
        print(f'Integrated departure {label}: alignment hold {last_hold - start_hold:.2f} s')
        if events['parked'] is None:
            print('  Trial ended before navigation')
            continue
        position = [median(sample[axis] for sample in run['final_camera_xy_by_time']) for axis in (1, 2)]
        error = math.dist(position, study['park_target_xy_mm'])
        duration = events['lane_brake'] - events['handoff']
        print(f"  {len(events['passes'])} passes, {duration:.2f} s from handoff to parking brake, "
              f"{events['parked']:.2f} s from first drive command to parked")
        peak = run['navigation_applied_duty']['maximum']
        print(f'  Parked axle {error:.1f} mm from target, peak applied drive {peak:.3%}')
        print('  ' + run['field_observation'])


def main():
    verify_exports()
    exposure = read_csv('drivetrain-exposure.csv')
    drive_count = sum(int(row['drive_count']) for row in exposure)
    distance_m = sum(float(row['estimated_distance_m']) for row in exposure)
    print(f'Driving archive: {drive_count:,} recorded drives, {distance_m / 1000:.2f} km estimated')
    contained, attempts, campaigns = parking_cohort_counts()
    print(f'Current-motor parking archive: {contained} contained finishes in {attempts} '
          f'scored or interrupted cycles across {campaigns} campaigns')
    print_route_and_startup_comparisons(read_json('route-and-startup-checks.json'))
    report_integrated_departures(read_json('integrated-bay-departures.json'))
    study = read_json('control-timing.json')
    logging_intervals, tick_intervals, write_lags = control_timing_intervals(study)
    stationary = study['stationary_logging_v30']
    threshold = 1.5 * 1000 / stationary['scheduled_rate_hz']
    print('v30 stationary matched windows: median and P95 start intervals')
    for mode, measurements in logging_intervals.items():
        for step, values in measurements.items():
            archived_p95 = sorted(values)[int(len(values) * .95)]
            print(f'  {mode} {step}: {median(values):.2f} / {archived_p95:.2f} ms, '
                  f'{sum(gap > threshold for gap in values)}/{len(values)} above {threshold:.0f} ms')
        durations = sorted(stationary['trials'][mode]['drive_call_durations_ns'])
        if len(durations) != len(measurements['drive_command']) + 1 or durations[0] <= 0:
            raise ValueError(f'Drive-call durations differ from the {mode} sample window')
        print(f'  {mode} drive command call duration P95: {durations[int(len(durations) * .95)] / 1e6:.2f} ms')
    print(f'v96 parking approach: {len(tick_intervals)} tick intervals, '
          f'{median(tick_intervals):.2f} / {p95(tick_intervals):.2f} ms median / P95')
    print(f'  {len(write_lags)} matched motor writes, {median(write_lags):.2f} / {p95(write_lags):.2f} ms '
          f'median / P95 from tick start, {max(write_lags):.2f} ms maximum')
    count, onset_duty, onset_speed, top_speed = drivetrain()
    print(f'June drivetrain: {count} duty settings, first median above the 0.01 m/s cut is '
          f'{onset_speed:.3f} m/s at {onset_duty:.0f}%, {top_speed:.3f} m/s maximum')
    battery_rows = list(battery_window_summary(read_json('battery-controller-windows.json')))
    for packs in ('previous', 'fresh'):
        group = [row for row in battery_rows if row['packs'] == packs]
        error = median(abs(row['speed_error_mps']) for row in group)
        integral = [row['integral_limit_percent'] for row in group]
        output = max(row['output_limit_percent'] for row in group)
        print(f'v50 {packs} packs: {error:.3f} m/s median absolute speed error across {len(group)} runs; '
              f'{min(integral):.1f}–{max(integral):.1f}% of window samples at the integral bound, '
              f'at most {output:.1f}% at the PWM ceiling')
    stationary = read_json('otos-stationary-registers.json')
    times, axes = otos_stationary_trace(stationary)
    print(f'OTOS low-speed interval: {len(times)} transactions over {times[-1] - times[0]:.3f} s')
    for name, (position, velocity, integrated) in zip(('X', 'Y'), axes, strict=True):
        print(f'  {name}: {max(position) - min(position):.1f} mm position span; '
              f'{median(velocity):.2f} mm/s median velocity; {integrated[-1]:.2f} mm integrated velocity')
    optical = stationary['optical']
    for allowance in optical['comparison_allowances_s']:
        frames = [(x, y) for t, x, y in optical['rows'] if allowance <= t <= allowance + stationary['window_duration_s']]
        x, y = zip(*frames)
        print(f'  Camera {optical["camera"]}, {allowance:.2f} s time allowance: {len(frames)} frames; '
              f'field spans {max(x) - min(x):.1f} mm X, {max(y) - min(y):.1f} mm Y')
    for lap, target, count, speed, duty, near_full in circle_speed_laps(read_json('circle-v100.json')):
        print(f'v100 circle lap {lap}: {speed:.3f} m/s optical median at {target:.1f} m/s '
              f'({count} windows), median applied duty {duty:.1f}%, near full for {near_full:.1f}% of steady time')
    open_route = read_json('v98-open-route.json')
    for direction, poses in open_route['directions'].items():
        inner, outer = zip(*open_route_clearances(open_route, poses))
        print(f'v98 Open {direction}: {len(poses)} planned poses, minimum inner clearance '
              f'{1000 * min(inner):.1f} mm, minimum outer clearance {1000 * min(outer):.1f} mm')
    lead_laps = list(pursuit_lead_laps(read_json('pursuit-feedback-lead.json')))
    for lap in lead_laps:
        print(f'v67 lap {lap["lap"]}, {lap["lead_ms"]} ms prediction at {lap["target_mps"]:.1f} m/s requested: '
              f'{lap["speed_mps"]:.2f} m/s measured, {lap["path_p95_mm"]:.1f} mm cross-track P95, '
              f'{lap["typical_steering_step"]:.4f} steering step RMS, '
              f'{lap["typical_yaw_residual_deg_s"]:.1f} deg/s detrended yaw RMS')
    for long, short in ((lead_laps[0], lead_laps[1]), (lead_laps[3], lead_laps[2])):
        comparable = long['straight_windows']
        improved = sum(all(after < before for before, after in zip(window, short['straight_windows'][side]))
                       for side, window in comparable.items())
        command = 100 * (1 - short['typical_steering_step'] / long['typical_steering_step'])
        yaw = 100 * (1 - short['typical_yaw_residual_deg_s'] / long['typical_yaw_residual_deg_s'])
        print(f'  {long["target_mps"]:.1f} m/s requested: both metrics lower on {improved}/{len(comparable)} '
              f'matched straights; median steering RMS down {command:.0f}%, yaw RMS down {yaw:.0f}%')
    for phase, runs in june_obstacle_phase_runs().items():
        finished = [row for row in runs if obstacle_finished(row)]
        print(f'Obstacle {phase}: {len(finished)}/{len(runs)} completed three laps and parked')
        if phase == 'validation':
            print(f'  Median recorded driving time: {obstacle_median_driving_time(finished):.1f} s')
    profile_counts = []
    for profile, rows in june_validation_configurations().items():
        complete = sum(map(obstacle_finished, rows))
        profile_counts.append(f'{profile} {complete}/{len(rows)}')
    print('  Validation by launch profile: ' + ', '.join(profile_counts))
    for recovery in june_recovery_summary(read_json('june-recovery-traces.json')):
        print(f'June recovery {recovery["run"]}: {recovery["hold_s"]:.2f} s hold, {recovery["release"]}, '
              f'maximum {recovery["max_settled_scans"]} settled scans; first LiDAR brake '
              f'{recovery["first_brake_after_resume_s"]:.2f} s after normal command returned; '
              f'{recovery["brake_episodes"]} brake and {recovery["reverse_episodes"]} reverse command episodes')
    for run in read_json('june-open-protection.json')['runs']:
        if [round(value, 2) for value in run['logged_clock_s']] != run['displayed_clock_s']:
            raise ValueError(f'Video and run clock mismatch for {run["run"]}')
        intervals = ', '.join(f'{label} {start:.2f}–{end:.2f} s' for label, start, end in june_open_interventions(run))
        print(f'June Open {run["run"]}: {run["completed_laps"]} laps, {run["logged_clock_s"][-1]:.2f} s; {intervals}')
    for layout, offsets in june_open_mid_section_offsets().items():
        pairs = ', '.join(f'{side} {first:.3f} to {second:.3f} m' for side, (first, second) in offsets.items())
        print(f'June Open {layout} layout, median outer-wall offset from lap one to lap two: {pairs}')
    pairs, recordings, methods = opposing_walls()
    print(f'Opposing walls: {pairs} paired scans from {recordings} recordings, absolute error P95')
    for method, (distance, angle) in methods.items():
        print(f'  {method}: {distance:.1f} mm separation, {angle:.2f} degrees parallelism')
    response = read_json('lidar-wall-response.json')
    for profile in response['profiles']:
        readings = profile['band_residuals_mm']
        print(f"Stationary HQ stop {profile['stop']}: {profile['gap_mm']:.0f} mm gap, "
              f"{median(readings['head_on']):.1f} mm head-on, {median(readings['oblique']):.1f} mm oblique")
    for subset, total, common, (straight, adjusted) in lidar_wall_holdouts(response):
        print(f'  {subset}: {common}/{total} common accepted fits, XY P95 {straight:.1f} to {adjusted:.1f} mm')
    for condition, (sweeps, policies) in open_layouts().items():
        print(f'Simulated Open layouts, {condition.lower()}: {sweeps} sweeps')
        for method, (rejected, over_limit, error) in policies.items():
            print(f'  {method}: {rejected + over_limit} rejected or over 20 mm '
                  f'({rejected} rejected), accepted P95 {error:.1f} mm')

    run = read_json('obstacle-decision-june.json')
    print(f"June Obstacle run {run['run_id']}: slot occupied at {run['presence']['time_s']:.2f} s, "
          f"colour saved at {run['colour_commit']['time_s']:.2f} s, gate locked at {run['gate_lock']['time_s']:.2f} s")
    queries = run['colour_queries']
    low_support, other, rejected_red = pillar_camera_sectors(queries)
    print(f'  Reproduced ring angles, widths and sampled pixel counts for {len(queries)} camera queries')
    print(f'  {low_support} below the valid-pixel minimum, {other} returned OTHER above it '
          f'({rejected_red} with the red-strength rejection flag)')
    lead_time, lookahead = pillar_steering(run)
    print(f"  Inside waypoint active {lead_time:.2f} s before lock, {lookahead:.3f} m lookahead and "
          f"{run['gate_lock']['steering_request_deg']:.2f} degrees requested at lock")
    lock_sample, pulse_us = steering_delivery(run)
    print(f"  Gate lock retained steering sequence {lock_sample['applied_seq']}, "
          f"with a reconstructed {pulse_us:.3f} µs pulse")
    print('Locked-lap corner transition')
    for passage, _, active, limited, peak in corner_transition_passes(read_json('june-corner-transition.json')):
        print(f"  Lap {passage['lap']}: cap at {passage['active_at_race_time_s']:.3f} s race time "
              f"for {passage['first_inactive_after_s']:.3f} s, request at cap after {limited['relative_s']:.3f} s, "
              f"peak request {peak['steering_request_deg']:+.1f} degrees after {peak['relative_s']:.3f} s, "
              f"OTOS speed {active[0]['otos_speed_mps']:.3f} to {active[-1]['otos_speed_mps']:.3f} m/s")
    parking = read_json('parallel-parking.json')
    endpoints = parking_endpoints(parking['parallel_parks'])
    distances = [distance for distance, _ in endpoints]
    margin = min(margins['mouth'] for _, margins in endpoints)
    print(f'Virtual-bay parking: {len(endpoints)} endpoints, {min(distances):.1f}-{max(distances):.1f} mm rear-axle target error, '
          f'{margin:.1f} mm minimum virtual mouth margin')
    clockwise, optical = clockwise_parking()
    print(f'Clockwise parking: {sum(row["park_complete"] for row in clockwise)}/{len(clockwise)} parked, '
          f'{len(optical)} scored optical endpoints, {median(distance for distance, _ in optical):.1f} mm median axle error, '
          f'{min(margin for _, margin in optical):.1f} mm minimum virtual mouth margin')
    clearance_groups = list(parked_clearance(read_json('parking-settled-clearance.json')))
    print('Settled virtual bay: onboard minus optical clearance')
    for campaign, rows in clearance_groups:
        over = [(difference, edge, row) for row in rows for edge, difference in row['difference'].items()]
        amount, edge, case = max(over, key=lambda entry: entry[0])
        threshold = campaign['previousScreenAllowanceMm']
        optimistic = sum(max(row['difference'].values()) > threshold for row in rows)
        print(f"  {campaign['version']}: {len(rows)}/{len(campaign['trials'])} optical finishes, "
              f"{amount:.1f} mm maximum overestimate at {edge} (cycle {case['trial']['cycle']}), "
              f'{optimistic} finishes with an edge overestimated by more than {threshold:g} mm')
        print(f"    Worst edge: {case['onboard'][edge]:.1f} mm onboard, {case['optical'][edge]:.1f} mm optical, "
              f"{case['heading_effect'][edge]:+.2f} mm due to the difference in heading")
    for (source, prior), (target, scored) in zip(clearance_groups, reversed(clearance_groups), strict=True):
        allowance = max(max(row['difference'].values()) for row in prior)
        residual = [max(row['difference'].values()) - allowance for row in scored]
        print(f"  {source['version']} allowance applied in {target['version']}: "
              f'{sum(value > 1e-9 for value in residual)} uncovered finishes, '
              f'{max(0.0, *residual):.1f} mm largest remaining overestimate')
    lane = parking['lane_stop_case']
    stop_x = lane['optical_stop_offset_xy_mm'][0]
    brake_x = stop_x - lane['otos_brake_to_rest_delta_mm'][0]
    print(f"  Interrupted run {lane['run']}: settled {stop_x:.1f} mm past target, brake inferred {brake_x:.1f} mm past target")
    translation = read_json('parking-translation-replay.json')
    _, _, frames, scores = next(row for row in parking_translation_terminal(translation) if row[0] == 'v96')
    faults = list(parking_translation_faults(translation))
    print(f'v96 translation replay: {frames} common terminal optical frames, {len(faults)} biased scans across both recordings')
    for policy, p95_mm in scores.items():
        peak = max(values[policy] for values in faults)
        print(f'  {policy}: {p95_mm:.1f} mm terminal disagreement P95, {peak:.1f} mm peak fault displacement')
    print('v64 parking: time to confirmed motion from the first logged drive sample')
    for (stage, controller), delays in parking_launch().items():
        print(f'  {stage}, {controller}: {min(delays):.3f}-{max(delays):.3f} s across {len(delays)} launches')


if __name__ == '__main__':
    main()
