"""Read-only adaptation of the navigation snapshot and recovery checks."""

import math
import threading

from .motion import is_stopped, scan_values
from .position_math import finite
from .race_clock import RaceClock


class Monitor(object):
    channels = ("scan", "odom", "wheel")

    def __init__(self, clock=None):
        self.clock = clock or RaceClock()
        self.lock = threading.RLock()
        self.samples = {}
        self.waiting = self.clock.time()
        self.generation = self.clock.generation
        self.settled = None

    def update(self, channel, stamp, value):
        """Store both arrival and source time. None explicitly invalidates a stream."""
        if channel not in self.channels:
            raise ValueError("Unknown sensor")
        with self.lock:
            arrival = self.clock.time()
            source = self.clock.from_wall(stamp)
            if value is None or not finite(stamp) or stamp <= 0:
                self.samples.pop(channel, None)
                return
            self.samples[channel] = (arrival, value, source)

    def scan_callback(self, msg):
        try:
            distances, unused = scan_values(msg)
            if any(d is None or not finite(d) for d in distances.values()):
                distances = None
        except (ValueError, TypeError, IndexError):
            distances = None
        self.update("scan", msg.header.stamp.to_sec(), distances)

    def odom_callback(self, msg):
        q = msg.pose.pose.orientation
        values = (q.x, q.y, q.z, q.w)
        yaw = None
        if (
            all(finite(v) for v in values)
            and abs(sum(v * v for v in values) - 1) <= 0.05
        ):
            yaw = math.atan2(
                2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
            )
        self.update("odom", msg.header.stamp.to_sec(), yaw)

    def wheel_callback(self, msg):
        velocity = msg.twist.twist
        values = (velocity.linear.x, velocity.linear.y, velocity.angular.z)
        self.update(
            "wheel",
            msg.header.stamp.to_sec(),
            values if all(finite(v) for v in values) else None,
        )

    def status(self):
        """Return diagnostic state and reason. This has no actuator interface."""
        with self.lock:
            now = self.clock.time()
            if self.clock.generation != self.generation:
                self.samples.clear()
                self.generation = self.clock.generation
                self.waiting, self.settled = now, None
                return "WAIT", "clock_step"
            for channel in self.channels:
                sample = self.samples.get(channel)
                if sample is None or not all(
                    -0.05 <= now - t <= 0.75 for t in sample[::2]
                ):
                    if self.waiting is None:
                        self.waiting = now
                    self.settled = None
                    return "WAIT", channel + "_missing_or_stale"
            if self.waiting is None:
                return "READY", "fresh"
            stamps = [t for sample in self.samples.values() for t in sample[::2]]
            velocity = self.samples["wheel"][1]
            if not all(
                self.waiting < t <= now + 0.05 and now - t <= 0.30 for t in stamps
            ):
                self.settled = None
                return "WAIT", "refresh_all"
            if not is_stopped(velocity) or abs(velocity[2]) >= 0.015:
                self.settled = None
                return "WAIT", "wheel_motion"
            if self.settled is None:
                self.settled = now
            if now - self.settled < 0.10 or min(stamps) <= self.settled:
                return "WAIT", "settling"
            self.waiting, self.settled = None, None
            return "READY", "recovered"
