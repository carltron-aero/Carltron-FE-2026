"""Exercise the field build's estimator age gate with synthetic, stationary inputs."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

root = Path(__file__).resolve().parent
sys.path[:0] = [str(root / "tools" / part) for part in ("measurement", "localization")]
from curve_shadow import ShadowFusion


class MapSupportTest(unittest.TestCase):
    def setUp(self):
        self.fusion = ShadowFusion(SimpleNamespace(t=0.0), [1.0, 1.0, 0.0])

    def sample(self, age, travel=0.105, residual=0.01, sigma=0.101):
        # Keep odometry fresh while varying only the accepted scan midpoint.
        self.fusion.snapshot = dict(
            row=[age, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, age], last_source=age,
            last_map=0.0, xy_sigma_m=sigma, otos_map_travel_m=travel,
            map_unapplied_m=residual, translation_quality={"translation_used": True},
            map_support=[],
        )
        return self.fusion.control_sample(age, allow_otos_travel=True).otos_travel_mode

    def test_age_boundaries_and_fresh_map_recovery(self):
        for age, expected in ((0.199, "relative"), (0.200, "slow"), (0.299, "slow")):
            with self.subTest(age=age):
                self.assertEqual(self.sample(age), expected)
        with self.assertRaisesRegex(ValueError, "map support stale"):
            self.sample(0.300)
        # Advance the same estimator to the next tick with a newly accepted scan.
        self.fusion.snapshot.update(last_map=0.301, last_source=0.310, xy_sigma_m=0.035,
                                    row=[0.310, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.310])
        self.assertEqual(self.fusion.control_sample(0.310, allow_otos_travel=True).otos_travel_mode, "")

    def test_travel_is_diagnostic_and_residual_still_matters(self):
        for distance in (0.105, 0.123, 0.201):
            self.assertEqual(self.sample(0.210, travel=distance), "slow")
        with self.assertRaisesRegex(ValueError, "covariance"):
            self.sample(0.210, residual=0.050)


if __name__ == "__main__":
    unittest.main()
