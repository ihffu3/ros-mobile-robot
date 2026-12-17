"""Deterministic replay of an observation outage and a clock adjustment."""

from __future__ import print_function
from navigation.monitor import Monitor
from navigation.race_clock import RaceClock


class Replay(object):
    def __init__(self):
        self.elapsed = 0.0
        self.offset = 0.0
        self.clock = RaceClock(self.wall, lambda: self.elapsed)
        self.monitor = Monitor(self.clock)

    def wall(self):
        return 1000.0 + self.elapsed + self.offset

    def tick(self, dt, speed=0.0, missing=()):
        self.elapsed += dt
        for name, value in [
            ("scan", dict.fromkeys(("front", "back", "left", "right"), 1.0)),
            ("odom", 0.0),
            ("wheel", (speed, 0.0, 0.0)),
        ]:
            if name not in missing:
                self.monitor.update(name, self.wall(), value)
        return self.monitor.status()


def main():
    replay = Replay()
    for dt, speed, skip, step in [
        (0.02, 0.0, (), 0),
        (0.12, 0.0, (), 0),
        (0.80, 0.0, ("scan",), 0),
        (0.02, 0.01, (), 0),
        (0.02, 0.0, (), 0),
        (0.12, 0.0, (), 0),
        (0.02, 0.0, (), -3),
        (0.02, 0.0, (), 0),
        (0.12, 0.0, (), 0),
    ]:
        replay.offset += step
        state, reason = replay.tick(dt, speed, skip)
        print("%5.2f s   %-5s  %s" % (replay.elapsed, state, reason))


if __name__ == "__main__":
    main()
