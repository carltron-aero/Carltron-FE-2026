"""Verify the actual Matrix project download and recount its saved case ledger."""

import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
from zipfile import ZipFile

EDITION = Path(__file__).resolve().parents[2]


RESULTS = 'models/simulink/full-mission/field-test/results/'
MODEL = RESULTS+'carltron_sensor_mission.slx'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive', type=Path, nargs='?',
                        default=EDITION/'models/simulink/Carltron-Matrix-MATLAB-Project.zip')
    parser.add_argument('--release', type=Path, default=EDITION/'models/simulink/project-release.json')
    args = parser.parse_args()
    release = json.loads(args.release.read_bytes())
    if sha256(args.archive.read_bytes()).hexdigest() != release['sha256']:
        raise ValueError('The archive does not match the published release fingerprint')
    with ZipFile(args.archive) as archive:
        manifest = json.loads(archive.read('SHA256.json'))
        members = archive.namelist()
        if len(members) != len(set(members)) or set(members) - {'SHA256.json'} != manifest.keys():
            raise ValueError('Archive member inventory differs from its manifest')
        for path, expected in manifest.items():
            if sha256(archive.read(path)).hexdigest() != expected:
                raise ValueError(f'Archive member fingerprint changed: {path}')
        if manifest[MODEL] != release['mission_model_sha256'] or len(manifest) != release['files_with_sha256']:
            raise ValueError('The editable model or file inventory differs from the release')

        fixtures = archive.read(RESULTS+'sightline-frozen-fixtures.json')
        scores = json.loads(archive.read(RESULTS+'sightline-paired-scores.json'))
        if sha256(fixtures).hexdigest() != scores['fixtures_sha256']:
            raise ValueError('The scored case list differs from the packaged case list')
        rows = csv.DictReader(archive.read(RESULTS+'sightline-requirements-ledger.csv').decode('utf-8').splitlines())
        indexed = {row['caseId']:row for row in rows if row['group']=='frozen'}
        required = ('observationPass', 'commandLeasePass', 'missionPass', 'noContact')
        total = {arm:0 for arm in ('reference','candidate')}
        for case_id, pair in scores['pairs'].items():
            for arm in total:
                row = indexed[f'{case_id}_{arm}']
                accepted = all(row[term] == '1' for term in required)
                if accepted != pair[arm]['accepted'] or (row['overallPass'] == '1') != accepted:
                    raise ValueError(f'Ledger differs from rated case {case_id} for {arm}')
                total[arm] += accepted
    print(f"Verified {len(manifest)} packed files and the editable model. Saved case acceptance: "
          f"reference {total['reference']}/{len(scores['pairs'])}, combined {total['candidate']}/{len(scores['pairs'])}.")


if __name__ == '__main__':
    main()
