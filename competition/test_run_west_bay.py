"""Exercise the field entry point with a simulated launcher and terminal."""

from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import run_west_bay


class WestBayTest(unittest.TestCase):
    def test_stationary_and_foreground_drive_use_unloaded_profile(self):
        for mode in ('stationary', 'run'):
            with (
                self.subTest(mode=mode),
                TemporaryDirectory() as folder,
                patch.object(run_west_bay, 'FIELD', Path(folder)),
                patch.object(run_west_bay, 'attempt') as attempt,
                patch.object(sys, 'argv', ['run_west_bay.py', mode]),
                patch.object(sys, 'platform', 'linux'),
                patch.object(sys.stdin, 'isatty', return_value=True),
                patch.object(sys.stdin, 'fileno', return_value=0),
                patch.object(run_west_bay.os, 'getpgrp', return_value=1, create=True),
                patch.object(run_west_bay.os, 'tcgetpgrp', return_value=1, create=True),
                patch.object(run_west_bay.signal, 'SIGHUP', 1, create=True),
                patch.object(run_west_bay.signal, 'signal'),
            ):
                self.assertEqual(run_west_bay.main(), 0)
                attempt.assert_called_once()
                selected_mode, batch, name = attempt.call_args.args
                self.assertEqual((selected_mode, name), (mode, 'west-bay'))
                self.assertTrue(batch.is_dir())
                self.assertEqual(batch.parent, Path(folder) / 'integration-runs')
                self.assertEqual(attempt.call_args.kwargs, {'loaded': False})

    def test_drive_requires_a_foreground_terminal(self):
        with (
            patch.object(sys, 'argv', ['run_west_bay.py', 'run']),
            patch.object(sys, 'platform', 'linux'),
            patch.object(sys.stdin, 'isatty', return_value=False),
            patch.object(run_west_bay, 'attempt') as attempt,
            patch('sys.stderr'),
        ):
            with self.assertRaises(SystemExit) as error:
                run_west_bay.main()
            self.assertEqual(error.exception.code, 2)
            attempt.assert_not_called()
