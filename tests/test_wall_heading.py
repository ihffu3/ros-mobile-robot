# -*- coding: utf-8 -*-
from __future__ import division
import math
import random
import unittest

from navigation import wall_heading as wall


class Scan(object):
    def __init__(self, ranges, angle_min, angle_increment):
        self.ranges, self.angle_min, self.angle_increment = (
            ranges,
            angle_min,
            angle_increment,
        )
        self.range_min, self.range_max = 0.15, 12.0


def back_wall_scan(depth, psi, noise=0.003, seed=1, obstacle=False):
    """车相对"背对后墙"逆时针转 psi；后墙距车体中心 depth（沿墙法线）。"""
    rng = random.Random(seed)
    n = 720
    inc = 2 * math.pi / n
    b = -depth / math.cos(psi)  # 车体坐标下墙线 x = tan(psi)*y + b
    ranges = []
    for i in range(n):
        a = -math.pi + i * inc
        denom = math.cos(a) - math.tan(psi) * math.sin(a)
        r = float("inf")
        if abs(denom) > 1e-6:
            t = (b - wall.LASER_X) / denom
            if t > 0:
                r = t + rng.gauss(0, noise)
        if obstacle and 2.6 < a < 2.75:  # 后方偏左一小段杂物，比墙近 0.1 m
            r = min(r, 0.9 * r)
        ranges.append(r if r < 12 else float("inf"))
    return Scan(ranges, -math.pi, inc)


class WallHeadingTest(unittest.TestCase):
    def setUp(self):
        self.cfg = wall.WALL_CONFIG.copy()

    def test_recovers_angle_at_start_and_task_depths(self):
        for depth in (0.25, 0.6, 1.2):
            for deg in (-15, -3, 0, 2.5, 12):
                fit = wall.fit_back_wall(
                    back_wall_scan(depth, math.radians(deg)), self.cfg
                )
                self.assertIsNotNone(fit, (depth, deg))
                self.assertLess(
                    abs(math.degrees(fit["psi"]) - deg),
                    0.35,
                    (depth, deg, math.degrees(fit["psi"])),
                )
                self.assertLess(abs(fit["distance"] - depth), 0.02)

    def test_obstacle_inside_sector_is_rejected_by_ransac(self):
        fit = wall.fit_back_wall(
            back_wall_scan(1.1, math.radians(4), obstacle=True), self.cfg
        )
        self.assertIsNotNone(fit)
        self.assertLess(abs(math.degrees(fit["psi"]) - 4), 0.35)

    def test_no_wall_or_too_steep(self):
        empty = Scan([float("inf")] * 720, -math.pi, 2 * math.pi / 720)
        self.assertIsNone(wall.fit_back_wall(empty, self.cfg))
        self.assertIsNone(
            wall.fit_back_wall(back_wall_scan(0.8, math.radians(35)), self.cfg)
        )

    def test_combine_and_reference(self):
        fits = [dict(psi=math.radians(v)) for v in (1.0, 1.1, 1.2)]
        self.assertAlmostEqual(
            wall.combine_fits(fits, math.radians(0.6)), math.radians(1.1)
        )
        self.assertIsNone(
            wall.combine_fits(fits + [dict(psi=math.radians(3))], math.radians(0.6))
        )
        # 发车 psi_start=0.5°（摆放或安装偏差），现在 psi=2.5°：车相对墙多转了 2°，航向目标应比当前 yaw 小 2°
        target = wall.heading_reference(0.3, math.radians(2.5), math.radians(0.5))
        self.assertAlmostEqual(target, 0.3 - math.radians(2.0))


if __name__ == "__main__":
    unittest.main()
