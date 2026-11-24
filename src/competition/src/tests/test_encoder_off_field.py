"""Exercise the encoder-off DriveBase with simulated hardware APIs."""
from contextlib import redirect_stderr
import io
from pathlib import Path
import sys
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'prod'))
from robot_core import drivebase
from robot_core.motion_process import MemoryOutputs
from robot_core.perception import parse_args


class EncoderOffFieldTest(unittest.TestCase):
    def config(self):
        return drivebase.DriveConfig(encoder_enabled=False, motor_profile='current-drive-brake')

    def test_no_encoder_object_or_hardware_request_on_live_constructor(self):
        # Invoke the normal hardware-selection branch while replacing PWM and LED I/O.
        # If the implementation attempts to construct a reader or decoder the test fails.
        with (patch.object(drivebase.DriveBaseV2, 'pwm', MemoryOutputs()),
              patch.object(drivebase, 'PWMLED', None),
              patch.object(drivebase, 'GPIODQuadratureReader') as reader,
              patch.object(drivebase, 'QuadratureDecoder') as decoder,
              patch.object(drivebase, 'RobustVelocityEstimator') as estimator):
            drive = drivebase.DriveBaseV2(self.config())
            drive.start()
            try:
                self.assertIsNone(drive.reader)
                self.assertIsNone(drive.decoder)
                self.assertIsNone(drive.estimator)
                telemetry = drive.get_telemetry()
                self.assertEqual(telemetry['feedback_source'], 'unavailable')
                self.assertFalse({'encoder_mps', 'measured_mps', 'position_m', 'rate_mps', 'count'} & telemetry.keys())
            finally:
                drive.stop()
            reader.assert_not_called()
            decoder.assert_not_called()
            estimator.assert_not_called()

    def test_fresh_otos_drives_stale_feedback_brakes_and_fresh_feedback_recovers(self):
        drive = drivebase.DriveBaseV2(self.config(), simulated_io=MemoryOutputs())
        now = time.monotonic()
        drive.set_target_speed(.30)
        drive._apply_current_motor_velocity(now, .01)
        self.assertEqual(drive.get_telemetry()['submode'], 'WAIT_SPEED')
        self.assertEqual(drive._route_output_mode, 'brake')
        drive.set_external_velocity_feedback(.12, now, 'otos_forward')
        drive._apply_current_motor_velocity(now+.01, .01)
        self.assertEqual(drive.get_telemetry()['feedback_source'], 'otos_forward')
        self.assertEqual(drive._route_output_mode, 'drive_brake')
        drive._apply_current_motor_velocity(now+.12, .01)
        self.assertEqual(drive._route_output_mode, 'brake')
        drive.set_external_velocity_feedback(.12, now+.13, 'gyro_lidar_forward')
        drive._apply_current_motor_velocity(now+.14, .01)
        self.assertEqual(drive.get_telemetry()['feedback_source'], 'gyro_lidar_forward')
        self.assertEqual(drive._route_output_mode, 'drive_brake')

    def test_encoder_off_rejects_encoder_dependent_profile(self):
        with self.assertRaises(ValueError):
            drivebase.DriveBaseV2(drivebase.DriveConfig(encoder_enabled=False), simulated_io=MemoryOutputs())
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            parse_args(['--lab-drivebase-without-encoder'])


if __name__ == '__main__':
    unittest.main()
