# -*- coding: utf-8 -*-
"""NTP-independent controller durations, with explicit ROS wall-stamp conversion."""
import os
import threading
import time as system_time


class RaceClock(object):
    def __init__(self, wall=None, steady=None, sleep=None):
        self._wall = wall or system_time.time
        # Python 2 on the vehicle has no time.monotonic; POSIX elapsed real time
        # from os.times is independent of system clock corrections.
        self._steady = steady or getattr(
            system_time, "monotonic", lambda: os.times()[4]
        )
        self._sleep = sleep or system_time.sleep
        self._lock = threading.RLock()
        self._origin_steady = self._steady()
        self._origin_wall = self._wall()
        self._offset = 0.0
        self.generation = 0

    def _sample(self):
        with self._lock:
            control = self._origin_wall + self._steady() - self._origin_steady
            wall = self._wall()
            offset = wall - control
            if abs(offset - self._offset) > 0.25:
                self.generation += 1
                self._offset = offset
            return control, wall

    def time(self):
        return self._sample()[0]

    def wall_time(self):
        return self._sample()[1]

    def from_wall(self, stamp):
        with self._lock:
            self._sample()
            # Keep a frozen ROS stamp frozen despite sub-tick wall sampling jitter.
            # Only a detected clock step changes the conversion epoch.
            return stamp - self._offset

    def sleep(self, seconds):
        self._sleep(seconds)
