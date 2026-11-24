"""Recover the first completed motor update in every v90 parking approach."""
import argparse
from bisect import bisect_left
from collections import defaultdict
from hashlib import file_digest, sha256
import json
from pathlib import Path
import re
import sys
import tarfile

WORKSPACE = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(WORKSPACE / 'tools/measurement'))
from session import read_records


CHANNEL = re.compile(r'/pwm([23])/(period|duty_cycle)$')
SOURCE_NAMES = ('parking_precision_live.py', 'parking_precision_core.py', 'real_bay_parking.py')


def digest(path):
    with path.open('rb') as file:
        return file_digest(file, 'sha256').hexdigest()


def export(campaign, archive, expected_archive_hash):
    receipt_file = campaign / 'campaign.json'
    samples_file = campaign / 'samples.jsonl'
    index_file = campaign / 'run.native/completion.json'
    receipt = json.loads(receipt_file.read_bytes())
    native = json.loads(index_file.read_bytes())
    if not receipt['finalized'] or receipt['stationary_only'] or not native['complete'] or not native['closed']:
        raise ValueError('Expected a finalized driven campaign and closed native recording')
    setup = receipt['setup']
    planned = len(setup['trials'])
    if digest(archive) != expected_archive_hash:
        raise ValueError('Controller archive checksum differs')
    with tarfile.open(archive) as bundle:
        sources = {}
        for name in SOURCE_NAMES:
            member = f'tools/measurement/{name}'
            content = bundle.extractfile(member).read()
            checksum = sha256(content).hexdigest()
            if checksum != setup['runtime_source_sha256'][name]:
                raise ValueError(f'Driven receipt identifies a different {name}')
            sources[member] = checksum

    samples = defaultdict(list)
    with samples_file.open(encoding='utf-8') as stream:
        for row in map(json.loads, stream):
            if row['event'] == 'real_bay_approach_sample' and row['restart'] == 0:
                samples[row['cycle']].append(row)

    motor_writes = []
    evidence = {path.relative_to(campaign).as_posix(): digest(path)
                for path in (receipt_file, samples_file, index_file)}
    for relative in native['results']['events']['chunks']:
        path = index_file.parent / relative
        evidence[path.relative_to(campaign).as_posix()] = digest(path)
        with path.open('rb') as stream:
            for _, body in read_records(stream):
                event = json.loads(body)
                match = CHANNEL.search(event.get('path', ''))
                if event['kind'] == 'existing_pwm_write' and match:
                    motor_writes.append((event['completed_ns'], int(match[1]), match[2], int(event['value'])))
    motor_writes.sort()
    times = [event[0] for event in motor_writes]

    attempts = {attempt['index']: attempt for attempt in receipt['real_bay_attempts'] if attempt['index']}
    records = []
    for cycle in range(1, planned + 1):
        attempt = attempts.get(cycle, {})
        item = dict(cycle=cycle, laneCm=setup['real_bay_cases'][cycle - 1]['lane_cm'],
                    completed=attempt.get('complete', False), receiptPolicy=attempt.get('approach_variant'),
                    firstCommand=None)
        records.append(item)
        if len(samples[cycle]) < 2:
            continue
        first, second = sorted(samples[cycle], key=lambda row: row['t'])[:2]
        start = round(first['t'] * 1e9)
        end = round(second['t'] * 1e9)
        low, high = bisect_left(times, start), bisect_left(times, end)
        before = {(channel, field): value for _, channel, field, value in motor_writes[:low]}
        item['firstCommand'] = dict(
            observedPolicy=first['approach_variant'], phase=first['velocity_phase'],
            requestedFraction=first['duty'], configuredInitialFraction=first['launch_preload_duty'],
            tickNs=start, nextTickNs=end, dutyBeforeNs=[before.get((n, 'duty_cycle')) for n in (2, 3)],
            periodNs=[before.get((n, 'period')) for n in (2, 3)],
            writes=[dict(completedNs=t, channel=n, field=field, valueNs=value)
                    for t, n, field, value in motor_writes[low:high]])

    return dict(run=receipt['label'], plannedCycles=planned, planSha256=setup['plan_sha256'],
                batteryLabel=receipt['battery_label'], controllerArchiveSha256=expected_archive_hash,
                controllerSourceSha256=sources, rawEvidenceSha256=evidence, cycles=records)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('campaign', type=Path)
    parser.add_argument('archive', type=Path)
    parser.add_argument('archive_sha256')
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    result = export(args.campaign, args.archive, args.archive_sha256)
    args.output.write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
