import math
from types import SimpleNamespace
import unittest

from navigation import motion


def scan(points):
    size = 3600
    increment = 2 * math.pi / size
    ranges = [float("inf")] * size
    for x, y in points:
        angle = math.atan2(y, x - 0.06)
        index = int(round((angle + math.pi) / increment)) % size
        ranges[index] = min(ranges[index], math.hypot(x - 0.06, y))
    return SimpleNamespace(
        header=SimpleNamespace(frame_id="laser_link"),
        ranges=ranges,
        angle_min=-math.pi,
        angle_increment=increment,
        range_min=0.01,
        range_max=12.0,
    )


class MotionSafety(unittest.TestCase):
    def test_diagonal_obstacle_blocks_new_quarter_turn(self):
        gap = motion.rotation_gap
        self.assertLess(gap(scan([(0.18, 0.16)])), 0.025)
        self.assertGreater(gap(scan([(1.0, 1.0)])), 0.025)
        self.assertIsNone(gap(scan([])))

    def test_rear_wall_behind_body_does_not_block_rightward_sweep(self):
        # A rear-wall return 5 mm behind the configured body is not in its lateral sweep.
        points = [(-0.175, -0.170), (0, -3.0), (0, 1.0), (2.0, 0), (-0.23, 0)]
        distances, clearance = motion.scan_values(scan(points))
        self.assertGreater(clearance["right"], 1.0)

    def test_side_wall_outside_body_does_not_block_forward_sweep(self):
        points = [(0.19, 0.155), (2.0, 0), (-0.23, 0), (0, 1.0), (0, -3.0)]
        distances, clearance = motion.scan_values(scan(points))
        self.assertGreater(clearance["front"], 1.0)

    def test_real_obstacles_inside_each_swept_strip_remain_detected(self):
        for direction, point in [
            ("right", (-0.165, -0.17)),
            ("left", (0, 0.17)),
            ("front", (0.19, 0)),
            ("back", (-0.19, 0)),
        ]:
            distances, clearance = motion.scan_values(scan([point]))
            self.assertIsNotNone(clearance[direction], direction)
            self.assertLess(clearance[direction], 0.025, direction)

    def test_one_centimetre_per_second_coasting_is_not_stopped(self):
        stopped = motion.is_stopped
        self.assertTrue(stopped((0.0, 0.0, 0.0)))
        self.assertFalse(stopped((0.01, 0.0, 0.0)))
        self.assertFalse(stopped((0.0, -0.01, 0.0)))

    def test_deceleration_is_faster_than_launch_ramp_in_both_directions(self):
        ramp = motion.ramp_velocity
        self.assertAlmostEqual(ramp(0.0, 0.5), 0.0225)
        self.assertAlmostEqual(ramp(0.0, -0.5), -0.0225)
        self.assertAlmostEqual(ramp(0.5, 0.1), 0.465)
        self.assertAlmostEqual(ramp(-0.5, -0.1), -0.465)
        self.assertEqual(ramp(0.5, 0.0), 0.0)
        self.assertEqual(ramp(-0.5, 0.0), 0.0)

    def test_parking_moves_faster_outside_three_centimetres(self):
        velocity = motion.axis_velocity
        self.assertGreaterEqual(velocity(0.034, 0.15, tolerance=0.03), 0.06)
        self.assertEqual(velocity(0.029, 0.15, tolerance=0.03), 0.0)

    def test_corridor_distance_can_converge_to_one_centimetre(self):
        velocity = motion.axis_velocity
        self.assertGreater(velocity(0.015, 0.12, tolerance=0.01), 0.0)
        self.assertEqual(velocity(0.009, 0.12, tolerance=0.01), 0.0)
        self.assertEqual(velocity(0.015, 0.12), 0.0)


if __name__ == "__main__":
    unittest.main()
