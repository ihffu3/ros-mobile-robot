import math
import unittest
from types import SimpleNamespace as Obj

from demo import Replay


class ObservationTest(unittest.TestCase):
    def setUp(self):
        self.replay = Replay()
        self.m = self.replay.monitor
        self.tick = self.replay.tick
        self.assertEqual(self.tick(0.01), ("WAIT", "settling"))
        self.assertEqual(self.tick(0.12), ("READY", "recovered"))

    def test_recovery_requires_new_data_not_repeated_polling(self):
        self.assertEqual(self.tick(0.8, missing=("scan",))[0], "WAIT")
        self.assertEqual(self.tick(0.02, 0.01), ("WAIT", "wheel_motion"))
        self.assertEqual(self.tick(0.02), ("WAIT", "settling"))
        self.replay.elapsed += 0.12
        self.assertEqual(self.m.status()[0], "WAIT")
        self.assertEqual(self.tick(0.01), ("READY", "recovered"))

    def test_no_reset_during_fresh_motion(self):
        self.assertEqual(self.tick(0.10, 0.01), ("READY", "fresh"))

    def test_clock_adjustment_discards_old_epoch(self):
        before = self.replay.clock.time()
        for shift in (-3, 6):
            self.replay.offset += shift
            self.assertEqual(self.tick(0.02), ("WAIT", "clock_step"))
            self.assertEqual(self.m.samples, {})
            self.assertGreater(self.replay.clock.time(), before)
            self.assertEqual(self.tick(0.02)[0], "WAIT")
            self.assertEqual(self.tick(0.12)[0], "READY")

    def test_bad_source_times(self):
        for offset in (-1.0, 0.1, float("nan")):
            self.m.update("odom", self.replay.wall() + offset, 0.0)
            self.assertEqual(self.m.status()[0], "WAIT")

    def test_wall_time_jitter_does_not_refresh_a_frozen_stamp(self):
        stamp = self.replay.wall()
        self.replay.offset += 0.02
        self.replay.elapsed += 0.9
        self.assertEqual(self.replay.clock.from_wall(stamp), stamp)
        self.assertEqual(self.replay.clock.generation, 0)

    def test_callbacks_reject_invalid_observations(self):
        header = Obj(stamp=Obj(to_sec=self.replay.wall), frame_id="laser_link")
        scan = Obj(
            header=header,
            angle_min=-math.pi,
            angle_increment=math.pi / 180,
            range_min=0.1,
            range_max=10,
            ranges=[2.0] * 360,
        )
        self.m.scan_callback(scan)
        self.assertIn("scan", self.m.samples)
        header.frame_id = "bad_frame"
        self.m.scan_callback(scan)
        q = Obj(x=0.0, y=0.0, z=0.0, w=0.0)
        self.m.odom_callback(Obj(header=header, pose=Obj(pose=Obj(orientation=q))))
        bad = Obj(linear=Obj(x=0.0, y=float("nan")), angular=Obj(z=0.0))
        self.m.wheel_callback(Obj(header=header, twist=Obj(twist=bad)))
        self.assertEqual(self.m.samples, {})
