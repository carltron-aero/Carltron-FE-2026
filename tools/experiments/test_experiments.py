"""Offline checks for the included numerical data and its manifest."""
import hashlib
import json
import math
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import render_figures as figures
import journal_results as journal


class DataValidationTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)

    def dataset(self, body='{"values": [1, 2]}'):
        path = self.root / 'example.json'
        path.write_text(body, encoding='utf-8')
        manifest = {'files': {'example.json': hashlib.sha256(path.read_bytes()).hexdigest()}}
        self.write_manifest(manifest)
        return manifest

    def write_manifest(self, manifest):
        (self.root / 'manifest.json').write_text(json.dumps(manifest), encoding='utf-8')

    def verify(self):
        with patch.object(figures, 'DATA', self.root):
            return figures.verify_data()

    def test_included_data_matches_its_manifest(self):
        self.assertEqual(len(figures.verify_data()['files']), 16)

    def test_git_preserves_the_hashed_export_bytes(self):
        repo = Path(__file__).resolve().parents[2]
        journal.verify_exports()
        exports = [f'tools/experiments/data/{name}' for name in figures.verify_data()['files']]
        exports.extend(f'docs/testing/data/{name}' for name in sorted(journal.EXPORTS))
        for relative in exports:
            with self.subTest(file=relative):
                raw = subprocess.check_output(
                    ['git', '-C', str(repo), 'hash-object', '--no-filters', '--', relative])
                stored = subprocess.check_output(
                    ['git', '-C', str(repo), 'hash-object', f'--path={relative}', '--', relative])
                self.assertEqual(raw, stored, 'Git must preserve the bytes covered by the manifest')

    def test_journal_open_results_keep_rejected_fits_in_the_denominator(self):
        sweeps, policies = journal.open_layouts()['Degraded']
        self.assertEqual(sweeps, 2304)
        rejected, over_limit, accepted_p95 = policies['fixed_nominal_inner']
        self.assertEqual((rejected, over_limit), (230, 152))
        self.assertAlmostEqual(accepted_p95, 23.3, delta=0.05)

    def test_open_route_uses_the_turned_outline_for_island_clearance(self):
        study = journal.read_json('v98-open-route.json')
        for direction, poses in study['directions'].items():
            with self.subTest(direction=direction):
                inner, outer = zip(*journal.open_route_clearances(study, poses))
                self.assertAlmostEqual(min(inner), .123867965644, places=10)
                self.assertAlmostEqual(min(outer), .1674, places=4)

    def test_island_contact_and_containment_have_zero_clearance(self):
        cases = (
            [(1, 1), (2, 1), (2, 2), (1, 2)],
            [(-2, -.1), (2, -.1), (2, .1), (-2, .1)],
            [(-2, -2), (2, -2), (2, 2), (-2, 2)],
            [(-.5, -.5), (.5, -.5), (.5, .5), (-.5, .5)],
        )
        for body in cases:
            with self.subTest(body=body):
                self.assertEqual(math.dist(*journal.closest_body_island(body, 1)), 0)

    def test_parking_launch_uses_first_qualifying_sample_and_keeps_interrupted_return(self):
        delays = journal.parking_launch()
        self.assertEqual(len(delays), 6)
        self.assertTrue(all(len(trials) == 3 for trials in delays.values()))
        self.assertAlmostEqual(delays['reverse_entry_turn', 'legacy'][0], 1.028869562)
        self.assertAlmostEqual(delays['reverse_entry_turn', 'calibrated_duty'][0], 0.093098906)
        self.assertAlmostEqual(delays['parking_turn', 'calibrated_duty'][-1], 0.124637131)

    def test_unchanged_fixture_passes(self):
        manifest = self.dataset()
        self.assertEqual(self.verify(), manifest)

    def test_changed_data_is_rejected(self):
        self.dataset()
        (self.root / 'example.json').write_text('{"values": [3]}', encoding='utf-8')
        with self.assertRaisesRegex(ValueError, 'hash differs'):
            self.verify()

    def test_missing_data_is_rejected(self):
        self.dataset()
        (self.root / 'example.json').unlink()
        with self.assertRaises(FileNotFoundError):
            self.verify()

    def test_unlisted_data_is_rejected(self):
        self.dataset()
        (self.root / 'extra.json').write_text('{}', encoding='utf-8')
        with self.assertRaisesRegex(ValueError, 'manifest differ'):
            self.verify()

    def test_paths_are_rejected_instead_of_reading_outside_data(self):
        for name in ['../outside.json', '..\\outside.json', '/absolute.json', 'C:\\outside.json', 'manifest.json']:
            with self.subTest(name=name):
                self.write_manifest({'files': {name: '0' * 64}})
                with self.assertRaisesRegex(ValueError, 'Invalid data filename'):
                    self.verify()

    def test_invalid_hash_is_rejected(self):
        manifest = self.dataset()
        for value in ['not-a-hash', 123, None]:
            with self.subTest(value=value):
                manifest['files']['example.json'] = value
                self.write_manifest(manifest)
                with self.assertRaisesRegex(ValueError, 'Invalid SHA-256'):
                    self.verify()

    def test_nonfinite_data_is_rejected_even_when_the_hash_matches(self):
        for value in ['NaN', 'Infinity', '-Infinity']:
            with self.subTest(value=value):
                self.dataset('{"value": ' + value + '}')
                with self.assertRaisesRegex(ValueError, 'Non-finite'):
                    self.verify()

    def test_empty_manifest_is_rejected(self):
        self.write_manifest({'files': {}})
        with self.assertRaisesRegex(ValueError, 'at least one'):
            self.verify()


if __name__ == '__main__':
    unittest.main()
