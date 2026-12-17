# -*- coding: utf-8 -*-
"""用激光拟合后围栏直线，测量车身相对围栏的偏角，仅用于离线诊断。

坐标：base_link，x 向前、y 向左，逆时针为正；激光安装在 x=+0.06 m、无偏转。
车相对"正对围栏"逆时针转了 psi 时，后墙在车体坐标里的方向是 (sin psi, cos psi)，
即墙线满足 x = tan(psi) * y + b，所以 psi = atan(斜率)。
本模块只做计算，不接触 ROS，可离线测试。
"""
from __future__ import division

import math
import random

LASER_X = 0.06
WALL_CONFIG = dict(
    sector_half_angle_deg=40,
    min_points=25,
    band_m=0.25,
    inlier_m=0.012,
    max_residual_m=0.012,
    min_span_m=0.15,
    max_wall_angle_deg=25,
    ransac_iterations=60,
)


def back_wall_points(
    ranges, angle_min, angle_increment, range_min, range_max, half_angle
):
    """车体坐标下、车后方 +/-half_angle 扇区内的有效激光点。"""
    points = []
    for i, r in enumerate(ranges):
        if (
            r is None
            or math.isnan(r)
            or math.isinf(r)
            or not range_min <= r <= range_max
        ):
            continue
        a = angle_min + i * angle_increment
        x, y = LASER_X + r * math.cos(a), r * math.sin(a)
        if x < 0 and abs(math.atan2(y, -x)) <= half_angle:
            points.append((x, y))
    return points


def _fit_line_x_of_y(points):
    """最小二乘 x = a*y + b；返回 (a, b, rms)。"""
    n = len(points)
    my = sum(p[1] for p in points) / n
    mx = sum(p[0] for p in points) / n
    syy = sum((p[1] - my) ** 2 for p in points)
    if syy < 1e-9:
        return None
    a = sum((p[1] - my) * (p[0] - mx) for p in points) / syy
    b = mx - a * my
    rms = math.sqrt(sum((p[0] - a * p[1] - b) ** 2 for p in points) / n) / math.sqrt(
        1 + a * a
    )
    return a, b, rms


def fit_back_wall(scan, cfg, rng=None):
    """返回 dict(psi, distance, inliers, rms, span) 或 None（看不清、拟合差、像别的墙）。

    步骤：取后方扇区点 → 只留"后墙距离中位数 +/- band"内的点（挡板端头、杂物多在带外）
    → RANSAC 找共线点 → 内点最小二乘 → 按点数、残差、覆盖长度、偏角范围逐项把关。
    """
    rng = rng or random.Random(7)
    points = back_wall_points(
        scan.ranges,
        scan.angle_min,
        scan.angle_increment,
        scan.range_min,
        scan.range_max,
        math.radians(cfg["sector_half_angle_deg"]),
    )
    if len(points) < cfg["min_points"]:
        return None
    depth = sorted(-p[0] for p in points)[len(points) // 2]
    points = [p for p in points if abs(-p[0] - depth) <= cfg["band_m"]]
    if len(points) < cfg["min_points"]:
        return None
    tol = cfg["inlier_m"]
    best = []
    for _ in range(int(cfg.get("ransac_iterations", 60))):
        p, q = rng.sample(points, 2)
        dy, dx = q[1] - p[1], q[0] - p[0]
        norm = math.hypot(dx, dy)
        if norm < 0.05:
            continue
        inliers = [
            s
            for s in points
            if abs((s[0] - p[0]) * dy - (s[1] - p[1]) * dx) / norm <= tol
        ]
        if len(inliers) > len(best):
            best = inliers
    if len(best) < cfg["min_points"]:
        return None
    line = _fit_line_x_of_y(best)
    if line is None:
        return None
    a, b, rms = line
    span = max(s[1] for s in best) - min(s[1] for s in best)
    psi = math.atan(a)
    if (
        rms > cfg["max_residual_m"]
        or span < cfg["min_span_m"]
        or abs(psi) > math.radians(cfg["max_wall_angle_deg"])
    ):
        return None
    return dict(
        psi=psi,
        distance=abs(b) / math.sqrt(1 + a * a),
        inliers=len(best),
        rms=rms,
        span=span,
    )


def combine_fits(fits, max_spread):
    """多帧结果取中位数；各帧相差太大（车在动、扫到别的东西）则不用。"""
    if not fits:
        return None
    values = sorted(f["psi"] for f in fits)
    if values[-1] - values[0] > max_spread:
        return None
    return values[len(values) // 2]


def heading_reference(yaw_now, psi_now, psi_start):
    """让车回到"与发车时相同的相对围栏朝向"所需的里程计航向目标。

    用 psi_now - psi_start 而不是 psi_now 本身：激光若有安装偏角、或发车摆放时有意的小角度，
    两次测量里相同的部分会抵消，只校正发车以来的漂移。
    """
    return math.atan2(
        math.sin(yaw_now - (psi_now - psi_start)),
        math.cos(yaw_now - (psi_now - psi_start)),
    )
