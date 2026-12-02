"""Verify that commissioning applies a rebuilt car's calibration without enabling hardware."""

from contextlib import redirect_stdout
import hashlib
import io
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import commission


class CommissionTest(unittest.TestCase):
    def test_surprise_check_reports_current_calibration_and_source(self):
        argv = ['commission.py', 'check', '--surprise-rule',
                '--depth-left', '/dev/left', '--depth-right', '/dev/right']
        with patch.object(sys, 'argv', argv), redirect_stdout(io.StringIO()) as output:
            commission.main()
        preview, field, identity = [json.loads(line) for line in output.getvalue().splitlines()]
        self.assertFalse(preview['drive_enabled'])
        self.assertTrue(field['drive_enabled'])
        self.assertEqual((field['race_mode'], field['direction'], field['start_source']), ('auto', 'auto', 'physical'))
        calibration = (commission.ROOT / 'sign-detector/calibration.json').read_bytes()
        self.assertEqual(identity['calibration_sha256'], hashlib.sha256(calibration).hexdigest())
        self.assertEqual(identity['sign_source'], 'onboard_depth_rgb_lidar')
        for name in ('source-manifest.json', 'dual-otos-manifest.json', 'live-signs-manifest.json'):
            content = (commission.ROOT / name).read_bytes().replace(b'\r\n', b'\n')
            self.assertEqual(identity['source_manifests_sha256'][name], hashlib.sha256(content).hexdigest())

    def test_calibration_reaches_both_modes_without_changing_field_start(self):
        with TemporaryDirectory() as folder:
            primary = Path(folder) / 'test-calibration.json'
            primary.write_text(json.dumps({
                'reference': 'rear_axle_midpoint', 'offset_x_m': 0.147, 'offset_y_m': -0.013,
                'offset_h_deg': 2.2, 'linear_scalar': 0.997, 'angular_scalar': 1.003,
            }), encoding='utf-8')
            argv = ['commission.py', 'check', '--primary-profile', str(primary), '--secondary-bus', '3',
                    '--camera-alignment', '--camera-bearing-offset-deg', '176.5']
            expected_profile = f'sha256:{hashlib.sha256(primary.read_bytes()).hexdigest()}'
            with patch.object(sys, 'argv', argv), redirect_stdout(io.StringIO()) as output:
                commission.main()
        preview, field = [json.loads(line) for line in output.getvalue().splitlines()]
        for run in (preview, field):
            self.assertEqual(run['primary_otos_profile'], expected_profile)
            self.assertEqual(run['primary_otos_offset_m_deg'], [0.147, -0.013, 2.2])
            self.assertEqual(run['primary_otos_scalars'], [0.997, 1.003])
            self.assertEqual(run['secondary_otos_bus'], 3)
            self.assertEqual(run['camera_bearing_offset_deg'], 176.5)
            self.assertFalse(run['virtual_signs'])
        self.assertEqual(preview['race_mode'], 'obstacle')
        self.assertFalse(preview['drive_enabled'])
        self.assertEqual(field['race_mode'], 'auto')
        self.assertEqual(field['start_source'], 'physical')
        self.assertTrue(field['start_gate'])

    def test_run_manifest_captures_custom_primary_and_mirrored_secondary(self):
        sys.path.insert(0, str(commission.ROOT / 'src/prod'))
        from robot_core import dual_otos
        from robot_core.perception import parse_args

        with (
            TemporaryDirectory() as folder,
            patch.object(sys, 'platform', 'linux'),
            patch.object(dual_otos, 'secondary_calibration', wraps=dual_otos.secondary_calibration) as resolve_secondary,
        ):
            flags = [*commission.BASE, *commission.FIELD, '--log-root', folder, '--secondary-otos-bus', '3',
                     '--otos-offset-y', '-0.013', '--camera-color-angle-offset-deg', '176.5']
            settings = parse_args(flags)
            manifest = json.loads(Path(settings.log_manifest).read_bytes())
        resolve_secondary.assert_called_once()
        self.assertEqual(manifest['otos_mount']['profile'], 'custom-arguments')
        self.assertEqual(manifest['otos_mount']['offset_y_m'], -0.013)
        self.assertEqual(manifest['secondary_otos_mount']['offset_y_m'], 0.013)
        self.assertEqual(manifest['secondary_otos_mount']['profile'], 'mirrored-primary')
        self.assertEqual(manifest['competition']['camera_bearing_offset_deg'], 176.5)
