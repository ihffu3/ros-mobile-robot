"""Hardware-free calculations shared by the stationary position recorder."""

from __future__ import division
import math


def finite(value):
    return not (math.isnan(value) or math.isinf(value))


def median(values):
    if not values:
        return None
    values = sorted(values)
    middle = len(values) // 2
    return (values[middle] + values[(len(values) - 1) // 2]) / 2.0


def sectors(ranges, angle_min, angle_increment, range_min, range_max, sensor):
    """Projected obstacle distances from base_link, within +/-8 degree sectors."""
    values = {name: [] for name in ("front", "back", "left", "right")}
    tx, ty, yaw = sensor
    for i, distance in enumerate(ranges):
        if not finite(distance) or not range_min <= distance <= range_max:
            continue
        angle = angle_min + i * angle_increment + yaw
        x = tx + distance * math.cos(angle)
        y = ty + distance * math.sin(angle)
        for name, forward, side in [
            ("front", x, y),
            ("back", -x, y),
            ("left", y, x),
            ("right", -y, x),
        ]:
            if forward > 0 and abs(math.atan2(side, forward)) <= math.radians(8):
                values[name].append(forward)
    return {
        name: {
            "median_m": median(v),
            "nearest_m": min(v) if v else None,
            "count": len(v),
        }
        for name, v in values.items()
    }


def angle_difference(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def pose_summary(samples):
    if not samples or any(not finite(v) for p in samples for v in p):
        raise ValueError("No finite position samples")
    x = sum(p[0] for p in samples) / len(samples)
    y = sum(p[1] for p in samples) / len(samples)
    yaw = math.atan2(
        sum(math.sin(p[2]) for p in samples), sum(math.cos(p[2]) for p in samples)
    )
    return dict(
        x_m=x,
        y_m=y,
        yaw_deg=math.degrees(yaw),
        x_std_m=math.sqrt(sum((p[0] - x) ** 2 for p in samples) / len(samples)),
        y_std_m=math.sqrt(sum((p[1] - y) ** 2 for p in samples) / len(samples)),
        yaw_std_deg=math.degrees(
            math.sqrt(
                sum(angle_difference(p[2], yaw) ** 2 for p in samples) / len(samples)
            )
        ),
        position_span_m=max(
            math.hypot(p[0] - samples[0][0], p[1] - samples[0][1]) for p in samples
        ),
        yaw_span_deg=max(
            abs(math.degrees(angle_difference(p[2], samples[0][2]))) for p in samples
        ),
    )


def quality(
    pose_count,
    scan_count,
    odom_count,
    pose_std,
    yaw_std,
    covariance_xy,
    covariance_yaw,
    odom_span,
    odom_yaw_span,
    max_speed,
    stale_count,
    missing_sectors,
):
    reasons = []
    for condition, reason in [
        (pose_count < 5, "insufficient_amcl_updates"),
        (scan_count < 10, "insufficient_scan_updates"),
        (odom_count < 10, "insufficient_odom_updates"),
        (stale_count > 0, "stale_or_missing_data"),
        (not finite(pose_std) or pose_std > 0.02, "position_unstable"),
        (not finite(yaw_std) or yaw_std > 2, "heading_unstable"),
        (not finite(covariance_xy) or covariance_xy > 0.05, "high_position_covariance"),
        (not finite(covariance_yaw) or covariance_yaw > 5, "high_heading_covariance"),
        (
            odom_span > 0.02 or odom_yaw_span > 2 or max_speed > 0.02,
            "robot_moved_during_sampling",
        ),
        (bool(missing_sectors), "missing_directional_ranges"),
    ]:
        if condition:
            reasons.append(reason)
    return {
        "usable": not reasons,
        "reasons": reasons,
        "absolute_position_verified": False,
    }
