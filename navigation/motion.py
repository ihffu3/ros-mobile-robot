"""Body-frame clearance and velocity profile calculations."""

import math

from .position_math import finite, sectors


def wrap_angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def axis_velocity(error, limit, tolerance=0.02):
    if abs(error) <= tolerance:
        return 0.0
    return math.copysign(min(limit, max(0.06, 1.8 * abs(error))), error)


def ramp_velocity(previous, requested):
    if not requested:
        return 0.0
    step = (
        0.035 if abs(requested) < abs(previous) or requested * previous < 0 else 0.0225
    )
    return max(previous - step, min(previous + step, requested))


def is_stopped(velocity):
    # Wheel feedback is quantized at 0.01 m/s; one residual step is still motion.
    return math.hypot(velocity[0], velocity[1]) < 0.005 and abs(velocity[2]) < 0.05


def rotation_gap(scan):
    gaps = []
    for i, value in enumerate(scan.ranges):
        if not finite(value) or not scan.range_min <= value <= scan.range_max:
            continue
        angle = scan.angle_min + i * scan.angle_increment
        x, y = 0.06 + value * math.cos(angle), value * math.sin(angle)
        if abs(x) < 0.17 and abs(y) < 0.15:
            continue
        gaps.append(math.hypot(x, y) - math.hypot(0.17, 0.15))
    return min(gaps) if gaps else None


def scan_values(scan):
    if scan.header.frame_id.lstrip("/") != "laser_link":
        raise ValueError("Unexpected laser frame")
    # shortcut: planar laser extrinsic is fixed by this robot's launch: x=+0.06 m.
    measured = sectors(
        scan.ranges,
        scan.angle_min,
        scan.angle_increment,
        scan.range_min,
        scan.range_max,
        (0.06, 0.0, 0.0),
    )
    distances = {
        key: value["median_m"] if value["count"] >= 3 else None
        for key, value in measured.items()
    }
    clearance = dict(front=None, back=None, left=None, right=None)
    for i, value in enumerate(scan.ranges):
        if not finite(value) or not scan.range_min <= value <= scan.range_max:
            continue
        angle = scan.angle_min + i * scan.angle_increment
        x, y = 0.06 + value * math.cos(angle), value * math.sin(angle)
        if abs(x) < 0.17 and abs(y) < 0.15:
            continue
        candidates = []
        # Parallel walls outside the configured body are outside its swept path.
        if abs(y) <= 0.15:
            if x >= 0.17:
                candidates.append(("front", x - 0.17))
            if x <= -0.17:
                candidates.append(("back", -x - 0.17))
        if abs(x) <= 0.17:
            if y >= 0.15:
                candidates.append(("left", y - 0.15))
            if y <= -0.15:
                candidates.append(("right", -y - 0.15))
        for key, gap in candidates:
            if clearance[key] is None or gap < clearance[key]:
                clearance[key] = gap
    return distances, clearance
