"""Recount the completed field placements and matched Obstacle runs."""

from collections import Counter
import json
from pathlib import Path
from statistics import median

from journal_results import verify_exports


DATA = Path(__file__).resolve().parents[2] / 'docs/testing/data'


def load(name):
    return json.loads((DATA / name).read_bytes())


def require(condition, message):
    if not condition:
        raise SystemExit(message)


def check_open():
    data = load('open-field-qualification.json')
    expected = (6, 20, 8, 16, 12, 2)
    require(len(data['shapes']) == len(expected), 'Expected six Open arrangements.')
    directions = Counter()
    for group, count in zip(data['shapes'], expected, strict=True):
        rows = group['finishes']
        require(len(rows) == len({row['case'] for row in rows}) == group['planned'] == count,
                f"Incorrect placement count for {group['id']}.")
        directions.update(row['direction'] for row in rows)
        times = [row['rank_time_s'] for row in rows]
        print(f"{group['id']}: {count}/{count}, {min(times):.2f}–{max(times):.2f} s, median {median(times):.2f} s")
    require(directions == {'CLOCK': 32, 'COUNTER': 32}, 'Unexpected Open direction coverage.')
    print('Open: 64 completed placements, 32 in each direction.')
    retries = Counter(row['event'] for row in data['retry_events'])
    print(f"Selected cohort ledgers record {retries['race_failed']} interrupted attempts and "
          f"{retries['transfer_failed']} interrupted positioning drives.")
    for heading, comparison in data['shape4_motion_comparison'].items():
        early = comparison['early']['motor_duty_pct']
        late = comparison['late']['motor_duty_pct']
        print(f"{heading} median duty: {early:.1f}% to {late:.1f}%; "
              f"matched entry speed change {comparison['paired_corner_entry_delta_mps']:+.2f} m/s.")


def check_obstacle():
    data = load('obstacle-layout01-qualification.json')
    before = [row for row in data['trials'] if row['candidate'] == 31]
    after = [row for row in data['trials'] if row['candidate'] == 32]
    require(len(before) == len(after) == 2, 'Expected two runs from each parking revision.')
    for row in after:
        sign = row['short_sign']
        require(row['race_laps'] == 3 and row['locked_gates'] == 12, 'Obstacle run did not complete its gate and lap checks.')
        require((sign['height_mm'], sign['observed_colour'], sign['passing_colour'], sign['lane'])
                == (50, 'green', 'red', 'inner_pass'), 'Unexpected short sign decision.')
        require(0 < sign['detector_publish_s'] < sign['gate_lock_logged_s'] < row['parked_s'],
                'Short sign decision is out of sequence.')
        require(row['parking']['staging_moves'] == 1, 'Expected a single reverse staging movement.')
        print(f"Obstacle parking revision: {row['parked_s']:.2f} s to parked after live short-sign decision.")
    times_before = [row['parking']['approach_to_parked_s'] for row in before]
    times_after = [row['parking']['approach_to_parked_s'] for row in after]
    print(f'Lane slowdown to parked: {min(times_before):.2f}–{max(times_before):.2f} s before, '
          f'{min(times_after):.2f}–{max(times_after):.2f} s after.')


def check_combined():
    data = load('combined-obstacle-qualification.json')
    by_name = {}
    for build in data['cohorts']:
        runs = build['runs']
        require(all(row['run'] not in by_name for row in runs), 'Repeated campaign run ID.')
        by_name.update((row['run'], row) for row in runs)
        parked = [row for row in runs if row['parked']]
        require(all(row['expected_direction'] == row['detected_direction'] for row in parked),
                'Parked outcome disagrees with the fixture direction.')
        require(all(row['confirmed_park_s'] is None for row in runs if not row['parked']),
                'An unfinished run has a parked time.')
        coverage = ', '.join(sorted({row['layout'] for row in parked}))
        print(f"Candidate {build['candidate']}: {len(parked)}/{len(runs)} parked confirmations. Layouts {coverage}.")
    gate = data['candidate55_seat_resolution']
    run = by_name[gate['run']]
    require(run['parked'] and gate['selected_seat'] != gate['competing_seat']
            and 0 < gate['decision_s'] < gate['pass_gate_s'] < run['confirmed_park_s']
            and gate['required_colour'] == 'red' and gate['lane'] == 'inner_pass',
            'The recorded seat decision, gate and finish are inconsistent.')
    print(f"Resolved short sign at {gate['decision_s']:.2f} s, followed by the gate at {gate['pass_gate_s']:.2f} s.")


if __name__ == '__main__':
    verify_exports()
    check_open()
    check_obstacle()
    check_combined()
