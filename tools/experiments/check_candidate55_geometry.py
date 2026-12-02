"""Reconstruct directional sign crossings and sampled nominal geometry from Candidate 55 logs."""

import argparse
from collections import Counter
import csv
from dataclasses import dataclass
import gzip
import hashlib
import io
import json
import math
from pathlib import Path
from statistics import median

from clearance_geometry import rectangle, signed_distance, transform


ROOT = Path(__file__).resolve().parents[2]
HERE = ROOT / "docs/testing/field-evidence/candidate55"
WALL_NAMES = ('west', 'south', 'east', 'north')
CLOCKWISE = ('bottom', 'left', 'top', 'right')
CLOCKWISE_TRAVEL = {'bottom': -1, 'left': 1, 'top': 1, 'right': -1}
MAX_BRACKET_S = 0.050
MAX_BRACKET_STEP_M = 0.10
MAX_BRACKET_YAW_RAD = 0.30


@dataclass(frozen=True)
class Sample:
    t: float
    pose: tuple
    line: int
    segment: int = 0
    sigma: float = None
    available: float = None
    source: float = None
    published: float = None
    map_age: float = None
    state: str = None
    leg: str = None


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def checked_file(name, checksum):
    data = (HERE / name).read_bytes()
    if name.endswith('.gz'):
        data = gzip.decompress(data)
    if sha256(data) != checksum:
        raise ValueError(f'Checksum mismatch: {name}')
    return data


def read_posterior(run):
    data = checked_file(run['posterior_file'], run['posterior_sha256_uncompressed'])
    rows = [json.loads(line) for line in data.splitlines()]
    samples, repeats = [], []
    segment = 0
    for line, row in enumerate(rows, 1):
        if not row['qualified']:
            segment += 1
            continue
        sample = Sample(row['pose_s'], (row['x_m'], row['y_m'], row['yaw_rad']), line,
                        segment, row['xy_sigma_m'], row['available_s'], row['source_s'],
                        row['published_s'], row['map_age_s'])
        values = (*sample.pose, sample.t, sample.available, sample.source,
                  sample.published, sample.sigma, sample.map_age)
        if not all(map(math.isfinite, values)) or max(sample.t, sample.source, sample.published) > sample.available:
            raise ValueError(f'Invalid qualified snapshot at line {line}')
        if samples and sample.t <= samples[-1].t:
            previous = samples[-1]
            if sample.t != previous.t or sample.pose != previous.pose:
                raise ValueError(f'Non-monotonic or conflicting pose at line {line}')
            repeats.append(sample)
            continue
        samples.append(sample)
    return rows, samples, repeats


def read_owner(run, field):
    data = checked_file(run['parking_owner_file'], run['parking_owner_sha256_uncompressed'])
    rows = list(csv.DictReader(io.StringIO(data.decode())))
    start_line, end_line = run['command_selected_archive_csv_lines']
    if [int(row['source_row']) for row in rows] != list(range(start_line, end_line + 1)):
        raise ValueError('Parking extract does not retain consecutive command rows')
    samples = [Sample(float(row['control_pose_t']), (float(row['control_x_m']) + field / 2,
               float(row['control_y_m']) + field / 2, math.radians(float(row['control_heading_deg']))),
               int(row['source_row']), available=float(row['t']), state=row['parking_state'], leg=row['parking_leg'])
               for row in rows if row['control_x_m'] and row['control_pose_t']]
    return samples, rows


def physical_pose(sample, run, field):
    x, y, yaw = sample.pose
    if run['physical_bay'] == 'North':
        return field - x, field - y, math.remainder(yaw + math.pi, 2 * math.pi)
    if run['physical_bay'] != 'South':
        raise ValueError(f"Unsupported bay rotation: {run['physical_bay']}")
    return sample.pose


def sample_record(sample, trigger):
    return {'pose_s': sample.t, 'trigger_relative_s': round(sample.t - trigger, 6),
            'source_line': sample.line, 'normalized_pose_m_m_rad': sample.pose,
            'available_s': sample.available, 'source_s': sample.source, 'published_s': sample.published,
            'map_age_s': sample.map_age, 'xy_sigma_m': sample.sigma,
            'parking_state': sample.state, 'parking_leg': sample.leg}


def window_summary(samples, raw, repeats, start, end):
    gaps = [b.t - a.t for a, b in zip(samples, samples[1:])]
    failed = Counter(row['reason'] for row in raw if start <= row['available_s'] <= end and not row['qualified'])
    return {'bounds_pi_s': [start, end], 'distinct_pose_count': len(samples),
            'equal_pose_repeats': sum(start <= sample.t <= end for sample in repeats),
            'first_pose_s': samples[0].t, 'last_pose_s': samples[-1].t,
            'uncovered_at_start_s': samples[0].t - start, 'uncovered_at_end_s': end - samples[-1].t,
            'unqualified_polls_by_reason': dict(failed), 'median_sample_gap_s': median(gaps),
            'max_sample_gap_s': max(gaps),
            'discontinuities': [{'before_pose_s': a.t, 'after_pose_s': b.t, 'before_line': a.line,
                                 'after_line': b.line, 'unqualified_polls_between': b.segment - a.segment}
                                for a, b in zip(samples, samples[1:])
                                if a.segment != b.segment or b.t - a.t > MAX_BRACKET_S]}


def crossing_events(samples, run, field):
    poses = [physical_pose(sample, run, field) for sample in samples]
    direction = run['direction']
    if direction not in ('CLOCK', 'COUNTER'):
        raise ValueError(f'Unsupported direction: {direction}')
    clockwise = direction == 'CLOCK'
    crossings, rejected = [], []
    for sign in run['signs']:
        section = sign['section']
        along = 0 if section in ('bottom', 'top') else 1
        across = 1 - along
        sign_position = (sign['x'], sign['y'])
        plane = sign_position[along]
        wall_at_zero = section in ('left', 'bottom')
        sign_depth = sign_position[across] if wall_at_zero else field - sign_position[across]
        direction_along = CLOCKWISE_TRAVEL[section] * (1 if clockwise else -1)
        if sign['original'] not in ('R', 'G'):
            raise ValueError(f"Invalid physical card colour for {sign['id']}")
        expected = 'inner' if (sign['original'] == 'R') == clockwise else 'outer'
        for before, after, a, b in zip(samples, samples[1:], poses, poses[1:]):
            if not (a[along] - plane) * direction_along < 0 <= (b[along] - plane) * direction_along:
                continue
            fraction = (plane - a[along]) / (b[along] - a[along])
            crossing_across = a[across] + fraction * (b[across] - a[across])
            depth = crossing_across if wall_at_zero else field - crossing_across
            if not 0 < depth < 1:
                continue
            dt = after.t - before.t
            item = {'sign': sign['id'], 'section': section, 'plane_m': plane,
                    'field_axis': 'xy'[along], 'direction_along': direction_along,
                    'bracket_pose_s': [before.t, after.t], 'bracket_lines': [before.line, after.line],
                    'bracket_duration_s': dt, 'bracket_xy_sigma_m': [before.sigma, after.sigma]}
            if (before.segment != after.segment or dt > MAX_BRACKET_S or
                    math.dist(a[:2], b[:2]) > MAX_BRACKET_STEP_M or
                    abs(math.remainder(b[2] - a[2], 2 * math.pi)) > MAX_BRACKET_YAW_RAD):
                rejected.append(item)
                continue
            offset = sign_depth - depth
            side = 'outer' if offset > 0 else 'inner' if offset < 0 else 'on_plane_center'
            time = before.t + fraction * dt
            item.update(plane_crossing_pi_s=time, elapsed_s=round(time - run['trigger_pi_s'], 6),
                        outward_signed_axle_offset_mm=round(offset * 1000, 3), expected_side=expected,
                        estimated_side=side, side_matches=(side == expected))
            crossings.append(item)
    crossings.sort(key=lambda item: item['plane_crossing_pi_s'])

    sections = CLOCKWISE if clockwise else tuple(reversed(CLOCKWISE))
    canonical = [sign['id'] for section in sections for sign in sorted(
        (sign for sign in run['signs'] if sign['section'] == section),
        key=lambda sign: sign['x'] if section in ('bottom', 'top') else sign['y'],
        reverse=CLOCKWISE_TRAVEL[section] * (1 if clockwise else -1) < 0)]
    count = len(canonical)
    start = canonical.index(crossings[0]['sign']) if crossings else 0
    expected_order = canonical[start:] + canonical[:start]
    sequence = [item['sign'] for item in crossings]
    laps, extra = divmod(len(sequence), count)
    confirmed = sequence == expected_order * laps and extra == 0 and not rejected
    for i, item in enumerate(crossings):
        item['lap'] = 1 + i // count if confirmed else None
    return {'directional_plane_crossings': len(crossings), 'laps_counted_from_sign_sequence': laps if confirmed else None,
            'matching_sides': sum(item['side_matches'] for item in crossings),
            'shortest_absolute_axle_offset_mm': min((abs(item['outward_signed_axle_offset_mm']) for item in crossings), default=None),
            'largest_crossing_bracket_s': max((item['bracket_duration_s'] for item in crossings), default=None),
            'crossings': crossings, 'rejected_brackets': rejected}


class Footprints:
    def __init__(self, body, samples, poses, trigger):
        self.samples = samples
        self.trigger = trigger
        self.polygons = [transform(body, pose) for pose in poses]
        self.bounds = [(min(x for x, _ in poly), min(y for _, y in poly), max(x for x, _ in poly),
                        max(y for _, y in poly)) for poly in self.polygons]

    def outer(self, field):
        measures = [(gap, index, wall) for index, (x0, y0, x1, y1) in enumerate(self.bounds)
                    for gap, wall in zip((x0, y0, field - x1, field - y1), WALL_NAMES)]
        gap, index, wall = min(measures)
        return {'minimum_mm': round(gap * 1000, 3), 'wall': wall,
                'sample': sample_record(self.samples[index], self.trigger)}

    def obstacle(self, bounds):
        lo, bottom, hi, top = bounds
        face = rectangle(*bounds)
        scores = sorted((math.hypot(max(lo - x1, x0 - hi, 0), max(bottom - y1, y0 - top, 0)), index)
                        for index, (x0, y0, x1, y1) in enumerate(self.bounds))
        best, contact_count = (math.inf, None), 0
        for lower_bound, index in scores:
            if lower_bound > max(0, best[0]):
                break
            gap = signed_distance(self.polygons[index], face)
            best = min(best, (gap, index))
            contact_count += gap <= 0
        gap, index = best
        return {'minimum_mm': round(gap * 1000, 3), 'sampled_model_contact_or_overlap_count': contact_count,
                'sample': sample_record(self.samples[index], self.trigger)}


def compute_run(run, geometry, body):
    trigger, field = run['trigger_pi_s'], geometry['field_m']
    clocks = run['clocks']
    nav_start, lane_stop = clocks['race_navigation_start_t'], trigger + clocks['race_ranking_time_s']
    parked = trigger + clocks['race_total_to_parked_s']
    raw, samples, repeats = read_posterior(run)
    course = [sample for sample in samples if nav_start <= sample.t <= lane_stop]
    footprint = Footprints(body, course, [physical_pose(sample, run, field) for sample in course], trigger)
    half_width = geometry['sign_width_m'] / 2
    signs = {sign['id']: footprint.obstacle((sign['x'] - half_width, sign['y'] - half_width,
             sign['x'] + half_width, sign['y'] + half_width)) for sign in run['signs']}
    owner, owner_rows = read_owner(run, field)
    owner_fp = Footprints(body, owner, [sample.pose for sample in owner], trigger)
    dividers = geometry['normalized_bay_dividers_bounds_m']
    parked_owner = [sample for sample in owner if sample.state == 'parked']
    parks = Footprints(body, parked_owner, [sample.pose for sample in parked_owner], trigger)
    bay = {'parking_owner_poses': {'first_pose_s': owner[0].t, 'last_pose_s': owner[-1].t,
          'sample_count': len(owner), 'rows_without_pose': len(owner_rows) - len(owner),
          'parked_sample_count': len(parked_owner), 'outer_wall_normalized': owner_fp.outer(field),
          'dividers': {name: owner_fp.obstacle(bounds) for name, bounds in dividers.items()},
          'park_confirmation_dividers': {name: parks.obstacle(bounds) for name, bounds in dividers.items()}}}
    for phase, low, high in [('departure', trigger, nav_start), ('parking', lane_stop, parked)]:
        selected = [sample for sample in samples if low <= sample.t <= high]
        model = Footprints(body, selected, [sample.pose for sample in selected], trigger)
        bay[f'{phase}_fused_posterior'] = {
            'sample_window': window_summary(selected, raw, repeats, low, high),
            'outer_wall_normalized': model.outer(field),
            'dividers': {name: model.obstacle(bounds) for name, bounds in dividers.items()}}
    return {'run': run['run'], 'layout': run['physical_layout'], 'direction': run['direction'],
            'trigger_pi_s': trigger, 'parked_pi_s': parked,
            'course_window': window_summary(course, raw, repeats, nav_start, lane_stop),
            'geometry_crossings': crossing_events(course, run, field),
            'course_gaps': {'outer': footprint.outer(field), 'inner_island': footprint.obstacle(geometry['island_bounds_m']),
                            'minimum_sign': min(signs, key=lambda sign: signs[sign]['minimum_mm']), 'signs': signs},
            'bay_gaps': bay}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--json', action='store_true', help='Print the reconstructed samples and crossing rows')
    args = parser.parse_args()
    inputs = json.loads((HERE / 'geometry_inputs.json').read_text(encoding='utf-8'))
    source = ROOT / inputs['geometry_calculator_source']
    if sha256(source.read_bytes().replace(b'\r\n', b'\n')) != inputs['geometry_calculator_sha256']:
        raise ValueError('Clearance calculator differs from the checked source')
    layout_card = ROOT / inputs['layout_source']
    if sha256(layout_card.read_bytes().replace(b'\r\n', b'\n')) != inputs['layout_card_sha256']:
        raise ValueError('The physical layout card differs from the checked course')
    body = json.loads(checked_file('parking_body.json', inputs['body_sha256']))
    results = {'model': 'Onboard rear-axle estimates and nominal planar geometry',
               'course_window': 'Navigation handoff through the lane stop before reverse parking',
               'crossing_method': 'Directional sign centre plane, interpolated from adjacent qualified raw pose epochs',
               'bracket_limits': {'duration_s': MAX_BRACKET_S, 'displacement_m': MAX_BRACKET_STEP_M,
                                  'yaw_change_rad': MAX_BRACKET_YAW_RAD},
               'runs': [compute_run(run, inputs, body) for run in inputs['runs']]}
    archived = json.loads((HERE / 'geometry_results.json').read_bytes())
    for fresh, saved in zip(results['runs'], archived['runs'], strict=True):
        crossings = fresh['geometry_crossings']
        saved_crossings = saved['geometry_crossings']
        keys = ('directional_plane_crossings', 'matching_sides', 'laps_counted_from_sign_sequence',
                'shortest_absolute_axle_offset_mm')
        counts = tuple(crossings[key] for key in keys)
        if counts != tuple(saved_crossings[key] for key in keys) or (counts[0], counts[1], counts[2]) != (21, 21, 3):
            raise ValueError(f"{fresh['run']}: directional crossing audit changed")
        for field in ('outer', 'inner_island'):
            if fresh['course_gaps'][field]['minimum_mm'] != saved['course_gaps'][field]['minimum_mm']:
                raise ValueError(f"{fresh['run']}: the {field} clearance changed")
        gap = fresh['course_gaps']['signs'][fresh['course_gaps']['minimum_sign']]['minimum_mm']
        saved_gap = saved['course_gaps']['signs'][saved['course_gaps']['minimum_sign']]['minimum_mm']
        if gap != saved_gap:
            raise ValueError(f"{fresh['run']}: the smallest sign clearance changed")
        if not args.json:
            print(f"Layout {fresh['layout']} {fresh['direction']}: {counts[1]}/{counts[0]} required-side axle crossings; "
                  f"{gap:.1f} mm minimum sampled sign gap from onboard pose and nominal geometry.")
    if args.json:
        print(json.dumps(results, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
