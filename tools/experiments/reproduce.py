"""Recalculate the short review from the evidence shipped in the journal."""

import argparse
import json
from math import isclose
import os
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

from journal_results import (
    june_validation_configurations, obstacle_finished, obstacle_median_driving_time,
    parking_cohort_counts, read_json, verify_exports,
)


ROOT = Path(__file__).resolve().parents[2]
FIELD_RECIPES = ROOT / 'docs/testing/field-recipes'


def check_script(path, *args):
    result = subprocess.run(
        [sys.executable, '-B', str(ROOT / path), *args], cwd=ROOT, check=True,
        stdout=subprocess.PIPE, encoding='utf-8', env={**os.environ, 'PYTHONIOENCODING': 'utf-8'},
    )
    return result.stdout.rstrip()


def run_setup(run_id):
    configurations = read_json('june-validation-configurations.json')
    assignments = {entry['run_id']: entry for entry in configurations['runs']}
    if run_id not in assignments:
        raise SystemExit(f'Unknown validation run: {run_id}')
    arguments = {entry['id']: entry for entry in configurations['argument_lists']}
    selected = assignments[run_id]
    rows = june_validation_configurations()
    config = arguments[selected['arguments']]
    row = next(row for row in rows[config['profile']] if row['run_id'] == run_id)
    print(json.dumps({
        'run': row, 'launch': config, 'recorded_manifest_sha256': selected['manifest_sha256'],
        'reference_parser_revision': configurations['parser_revision'],
        'reference_parser_sha256': configurations['parser_sha256'],
    }, indent=2))


def check_recorded_gate():
    # Import the hardware-free planner directly. Loading the package as a whole
    # also loads perception and its Pi-side dependencies.
    sys.path.insert(0, str(ROOT / 'src/competition/src/prod/robot_core'))
    from navigation_global import _gate_decisions

    record = read_json('obstacle-decision-june.json')
    section = record['slot'].split('_')[0]
    x, y = record['nominal_slot_xy_m']
    sign = dict(id=record['slot'], section=section, known=True, x=x, y=y,
                known_color=record['colour_commit']['colour'])
    # Use the release's lane bounds without changing the planner's saved state.
    settings = SimpleNamespace(navigation_min_lane_m=.20, navigation_max_lane_m=.82,
                               navigation_state_mutations_allowed=False)
    logged = record['gate_lock']
    decisions = _gate_decisions('CLOCK', [sign], settings)
    chosen = decisions[section, logged['gate_index']]
    if chosen['obstacle_ids'] != [record['slot']] or chosen['lane_name'] != logged['lane']:
        raise ValueError(f"Recorded passing decision does not match: {chosen}")
    gate = chosen['gate_idx'] + 1
    print(f"\nRecorded sign {record['slot']} ({sign['known_color']}, clockwise): "
          f"release selects {chosen['lane_name']} at {section} gate {gate}, "
          f"{chosen['lane_m']:.2f} m from the outer wall. Matches the driven log.")


def check_recorded_runs():
    for summary in read_json('obstacle-physical-rehearsals-2026-11-24.json')['runs']:
        run_id = summary['run']
        receipt = json.loads((FIELD_RECIPES / (run_id + '.json')).read_bytes())
        parking = receipt['parking']
        if (len(receipt['physical_signs']) != 6 or len(parking['laps_s']) != 3 or not parking['parked']
                or not isclose(parking['total_s'], summary['parked_s'], abs_tol=1e-6)):
            raise ValueError(f'{run_id}: rehearsal receipt differs from the field summary')
        print(f"  {run_id}: 3 laps, parked after {parking['total_s']:.2f} s")

    film = json.loads((ROOT / 'video/open-observations.json').read_bytes())
    run_id = film['run']
    receipt = json.loads((FIELD_RECIPES / (run_id + '.json')).read_bytes())
    timing = receipt['demo_timing']
    duration = timing['confirmed_finish_t'] - timing['first_drive_command_t']
    gates = timing['lap_gate_elapsed_s']
    if (len(gates) != 3 or not 0 < gates[0] < gates[1] < gates[2] < duration
            or not receipt['open_finished']
            or not isclose(duration, film['timing']['confirmed_finish_s'], abs_tol=1e-6)
            or any(not isclose(gate, saved, abs_tol=1e-6)
                   for gate, saved in zip(gates, film['timing']['lap_gates_s'], strict=True))):
        raise ValueError(f'{run_id}: rehearsal receipt differs from the film timing')
    print(f'  {run_id}: 3 Open laps, confirmed finish after {duration:.2f} s')


def summary():
    profiles = june_validation_configurations()
    runs = [row for group in profiles.values() for row in group]
    finished = [row for row in runs if obstacle_finished(row)]
    print(f'Obstacle validation campaign: {len(finished)}/{len(runs)} completed three laps and parked.', flush=True)
    print(f'Median time to the three-lap stop command: {obstacle_median_driving_time(finished):.1f} s')
    startup = read_json('physical-start-campaign.json')
    by_direction = startup['directions']
    if (not all(startup[key] == len(runs) for key in (
            'attempts', 'physical_start_input', 'onboard_obstacle_mode_selected', 'onboard_direction_selected'))
            or sum(row['attempts'] for row in by_direction.values()) != len(runs)
            or sum(row['finished'] for row in by_direction.values()) != len(finished)):
        raise ValueError('Physical startup tally differs from the campaign totals')
    print('Verified physical startup tally against the campaign totals: '
          + ', '.join(f"{row['finished']}/{row['attempts']} {direction}"
                      for direction, row in by_direction.items()))
    finished_ids = {row['run_id'] for row in finished}
    for profile, group in profiles.items():
        for row in group:
            if row['run_id'] not in finished_ids:
                print(f"  Timeout under profile {profile}: {row['laps']} lap(s), parking unconfirmed")

    contained, attempts, campaigns = parking_cohort_counts()
    print(f'\nCurrent-motor parking trials: {contained}/{attempts} finished inside the bay '
          f'across {campaigns} campaigns.')
    print('\nFilmed field runs from first authorised moving command to the recorded finish:')
    check_recorded_runs()
    check_recorded_gate()

    print('\nOpen field trials on the physical 1.4 m island:')
    for run in read_json('open-physical-trials.json')['runs']:
        clocks = run['clock']
        duration = clocks['confirmed_rest'] - clocks['moving_request']
        print(f"  {run['run']}: {len(clocks['lap_gates'])} laps, confirmed rest after {duration:.2f} s")

    print('\nField run 2225a and the saved parking rest check:')
    print(check_script('docs/testing/field-2225a/check.py', '--control-only'))

    print('\nWest-bay source and recorded field results:')
    print(check_script('src/competition/verify.py'))
    field = json.loads((ROOT / 'src/competition/field-results.json').read_bytes())
    for condition in ('clean', 'loaded'):
        run = field[condition]
        settings = run['settings']
        speed = run['full_target_onboard_speed_mps']['median']
        parked = 'parked' if run['completion']['parked'] else 'parking unconfirmed'
        print(f"  {condition}: {settings['lap_ceiling_mps']:.2f} m/s request, "
              f"{speed:.3f} m/s median at full request, {parked} at {run['mission_s']:.2f} s")


def main():
    if sys.version_info < (3, 12):
        raise SystemExit('This evidence check requires Python 3.12 or newer.')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--campaign-run', '--june-run', metavar='ID', help='print exact recorded arguments and outcome')
    args = parser.parse_args()
    verify_exports()
    if args.campaign_run:
        run_setup(args.campaign_run)
    else:
        summary()


if __name__ == '__main__':
    main()
