#!/usr/bin/env python3
"""FSR-guided closing steps: pure logic, no ROS, serial or hardware."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/cablebot_gripper'))
from cablebot_gripper.fsr_close import close_until_fsr


class Rig:
    """Stand-in jaw: each commanded angle takes 1 s; the FSR is a function of the angle."""
    def __init__(self, fsr):
        self.fsr, self.angle, self.time, self.sent = fsr, 60.0, 0.0, []

    def send(self, angle):
        self.angle = angle
        self.sent.append(angle)
        self.time += 1.0

    def run(self, **kw):
        args = dict(angle=60.0, limit=40.0, step=2.0, threshold=700, stall_time=3.0, change=10)
        args.update(kw)
        return close_until_fsr(self.send, lambda: self.fsr(self.angle), now=lambda: self.time, **args)


class FsrClose(unittest.TestCase):
    def test_already_at_threshold_sends_nothing(self):
        rig = Rig(lambda a: 713)
        self.assertEqual(rig.run(), ('reached', 60.0, 713))
        self.assertEqual(rig.sent, [])

    def test_closes_until_threshold(self):
        rig = Rig(lambda a: int(300 + (60 - a) * 100))   # +200 counts per 2 degree step
        outcome, angle, value = rig.run()
        self.assertEqual((outcome, angle), ('reached', 56.0))
        self.assertGreaterEqual(value, 700)
        self.assertEqual(rig.sent, [58.0, 56.0])

    def test_empty_jaws_stall_after_three_seconds_and_back_off(self):
        rig = Rig(lambda a: 3)
        self.assertEqual(rig.run(), ('stalled', 60.0, 3))
        self.assertEqual(rig.sent, [58.0, 56.0, 54.0, 60.0])   # 3 s of steps, then back to the start

    def test_stall_below_threshold_keeps_the_angle_of_the_last_change(self):
        rig = Rig(lambda a: 500 if a <= 56 else 300)   # rises once, then flat below the threshold
        self.assertEqual(rig.run(), ('stalled', 56.0, 500))
        self.assertEqual(rig.sent[-1], 56.0)

    def test_limit_stops_the_travel(self):
        rig = Rig(lambda a: int(100 + (60 - a) * 20))   # keeps rising, never reaches 700
        outcome, angle, _ = rig.run(limit=52.0)
        self.assertEqual((outcome, angle), ('limit', 52.0))
        self.assertEqual(min(rig.sent), 52.0)

    def test_narrow_plug_gets_time_to_reach_the_pad(self):
        # Nothing on the FSR until 54 deg (real RJ45, 2026-11-26), then it rises.
        fsr = lambda a: 3 if a > 54 else int(200 + (54 - a) * 130)
        rig = Rig(fsr)
        self.assertEqual(rig.run(stall_time=1.0)[0], 'stalled')            # one flat step ends it
        rig = Rig(fsr)
        outcome, angle, value = rig.run(stall_time=1.0, contact=30, contact_time=3.0)
        self.assertEqual((outcome, angle), ('reached', 50.0))

    def test_stall_after_contact_uses_the_short_time(self):
        rig = Rig(lambda a: 3 if a > 56 else 300)   # contact at 56, then flat below the threshold
        self.assertEqual(rig.run(stall_time=1.0, contact=30, contact_time=3.0), ('stalled', 56.0, 300))
        self.assertEqual(rig.sent, [58.0, 56.0, 54.0, 56.0])

    def test_empty_jaws_with_contact_time(self):
        rig = Rig(lambda a: 3)
        self.assertEqual(rig.run(stall_time=1.0, contact=30, contact_time=3.0), ('stalled', 60.0, 3))
        self.assertEqual(rig.sent, [58.0, 56.0, 54.0, 60.0])

    def test_no_reading_stops(self):
        rig = Rig(lambda a: None)
        self.assertEqual(rig.run(), ('no_fsr', 60.0, None))
        self.assertEqual(rig.sent, [])

    def test_closing_with_increasing_angles(self):
        rig = Rig(lambda a: int(300 + (a - 60) * 100))
        outcome, angle, _ = rig.run(limit=80.0)
        self.assertEqual((outcome, angle), ('reached', 64.0))


if __name__ == '__main__':
    unittest.main()
