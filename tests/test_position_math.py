import math
import unittest
from navigation import position_math as m


class PositionMathTest(unittest.TestCase):
    def test_scan_angles_and_sensor_offset(self):
        # Four returns: back, right, front, left. Laser is 6 cm ahead of base.
        result = m.sectors([2, 3, 4, 5], -math.pi, math.pi / 2, 0.1, 10, (0.06, 0, 0))
        self.assertAlmostEqual(result["front"]["median_m"], 4.06)
        self.assertAlmostEqual(result["back"]["median_m"], 1.94)
        self.assertAlmostEqual(result["left"]["median_m"], 5)
        self.assertAlmostEqual(result["right"]["median_m"], 3)

    def test_sensor_rotation_and_invalid_ranges(self):
        result = m.sectors(
            [2, float("nan"), float("inf"), 0],
            0,
            math.pi / 2,
            0.1,
            10,
            (0, 0, math.pi / 2),
        )
        self.assertEqual(result["left"]["count"], 1)
        self.assertIsNone(result["front"]["median_m"])

    def test_angle_wrap_and_pose_scatter(self):
        p = m.pose_summary([[1, 2, math.radians(179)], [1, 2, math.radians(-179)]])
        self.assertAlmostEqual(abs(p["yaw_deg"]), 180)
        self.assertAlmostEqual(p["yaw_std_deg"], 1)

    def test_no_pose_is_not_valid(self):
        with self.assertRaises(ValueError):
            m.pose_summary([])

    def test_quality_rejects_missing_stale_moving_or_uncertain_data(self):
        base = dict(
            pose_count=10,
            scan_count=30,
            odom_count=30,
            pose_std=0.001,
            yaw_std=0.1,
            covariance_xy=0.02,
            covariance_yaw=2,
            odom_span=0.001,
            odom_yaw_span=0.1,
            max_speed=0.0,
            stale_count=0,
            missing_sectors=[],
        )
        self.assertTrue(m.quality(**base)["usable"])
        for change in [
            dict(scan_count=0),
            dict(stale_count=1),
            dict(max_speed=0.1),
            dict(covariance_xy=0.5),
            dict(missing_sectors=["front"]),
            dict(odom_span=0.05),
        ]:
            args = dict(base)
            args.update(change)
            self.assertFalse(m.quality(**args)["usable"], change)
