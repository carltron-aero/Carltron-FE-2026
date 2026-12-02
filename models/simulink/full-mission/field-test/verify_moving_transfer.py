"""Recheck the saved moving-car Matrix decisions from optical and camera samples."""

import csv
import json
from math import isclose, isfinite
from pathlib import Path


RESULTS = Path(__file__).resolve().parent / 'results'
EVIDENCE = RESULTS / 'moving-transfer'


def optical_crossings(path, pillar, max_gap, commit):
    with path.open(newline='', encoding='utf-8') as stream:
        rows = [tuple(float(row[key]) for key in ('relativeS', 'rearXmm', 'rearYmm', 'headingDeg'))
                for row in csv.DictReader(stream)]
    if not rows or not all(isfinite(value) for row in rows for value in row):
        raise ValueError(f'Invalid optical samples in {path.name}')
    crossings = []
    lead = None
    for (t0, x0, y0, h0), (t1, x1, y1, h1) in zip(rows, rows[1:]):
        span = t1 - t0
        if span <= 0:
            raise ValueError(f'Unordered optical clock in {path.name}')
        if span > max_gap:
            continue
        if t0 <= commit < t1:
            lead = pillar[1] - (y0 + (commit - t0) / span * (y1 - y0))
        if y0 < pillar[1] <= y1 and 60 <= h0 <= 120 and 60 <= h1 <= 120:
            fraction = (pillar[1] - y0) / (y1 - y0)
            offset = x0 + fraction * (x1 - x0) - pillar[0]
            if abs(offset) <= 450:
                crossings.append((t0 + fraction * span, offset))
    return crossings, lead


def inspect_run(run, source):
    name = run['run']
    colour = run['recipe']['colour']
    commit = run['commitS']
    crossings, lead = optical_crossings(EVIDENCE / run['optical'], source['pillarXYmm'],
                                       source['maximumBracketS'], commit)
    offsets = [offset for _, offset in crossings]
    reference = run['referenceOffsetsMm']
    if len(offsets) != len(reference) or not all(
        isclose(value, recorded, abs_tol=.001, rel_tol=0) for value, recorded in zip(offsets, reference)
    ):
        raise ValueError(f'{name}: optical crossing offsets differ from the archived audit')

    qualified = [row for row in run['camera']
                 if row['injected'] and row['qualified'] and row['exposureS'] <= row['availableS']]
    used_ids = set(run['voteIDs'])
    timely = {row['id']: row for row in qualified if row['availableS'] <= commit}
    used = [row for key, row in timely.items() if key in used_ids]
    supported = sum(row['colour'] == colour for row in used)
    if (not used_ids or len(used) != len(used_ids) or run['committedColour'] != colour
            or 'fallback' in run['decisionSource'].lower()):
        raise ValueError(f'{name}: camera vote provenance is incomplete')
    if run['registeredReader']:
        early_red = [row for row in qualified if not row['revealed'] and row['bearing'] == 'RED']
        visible_green = [row for row in qualified if row['revealed'] and row['bearing'] == 'GREEN']
        if (not early_red or not visible_green or not supported
                or any(row['colour'] != row['registered'] for row in qualified)
                or any(row['colour'] != 'OTHER' for row in early_red)
                or any(row['colour'] != 'GREEN' for row in visible_green)
                or any(row['colour'] != 'OTHER' and not (row['colour'] == 'GREEN' and row['revealed'])
                       for row in used)):
            raise ValueError(f'{name}: registered camera evidence differs from the archive')
    elif supported != len(used_ids):
        raise ValueError(f'{name}: some cited camera votes do not support the recorded colour')

    sign = {'RED': 1, 'GREEN': -1}[colour]
    correct = sum(sign * offset >= source['sideThresholdMm'] for offset in offsets)
    # A planned side and a parked flag cannot certify the actual passage.
    complete = (correct == len(crossings) == 3 and crossings[0][0] - commit > .25
                and run['journalComplete'] and run['parked'] and run['returnCode'] == 0)
    if lead is None:
        raise ValueError(f'{name}: no qualified optical bracket at commitment')
    return correct, len(crossings), lead, complete, supported


def main():
    source = json.loads((EVIDENCE / 'runs.json').read_bytes())
    print('Moving car, virtual signs and independent optical scoring:')
    for run in source['runs']:
        correct, total, lead, complete, supported = inspect_run(run, source)
        status = 'passed audit' if complete else 'did not pass audit'
        print(f"  {run['run']}: {correct}/{total} sides, {lead:.0f} mm to crossing at commitment, "
              f'{supported} timely supporting votes, {status}')

    simulation = json.loads((RESULTS / 'approach-reveal-scores.json').read_bytes())
    print('Saved Simulink study, nominal LiDAR and camera reveal lines:')
    for case in simulation:
        lidar = 1000 * case['recipe']['lidarRevealLeadM']
        camera = 1000 * case['recipe']['cameraRevealLeadM']
        finish = 'parked' if case['parked'] else f"stopped {1000 * case['final_axle_lead_m']:.0f} mm before the line"
        print(f"  {lidar:.0f}/{camera:.0f} mm: {case['correct_course_crossings']}/"
              f"{case['expected_course_crossings']} sides, {finish}")


if __name__ == '__main__':
    main()
