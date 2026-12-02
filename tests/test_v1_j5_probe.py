import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from openarm_v1_zero import drive_probe_command


class WristProbeTests(unittest.TestCase):
    def test_drive_closes_wrist_loop_for_both_feedback_directions(self):
        for speed in (-.4, -.31, .31, .4):
            for target in (-3., 3.):
                ff, (position, velocity, kp, kd) = drive_probe_command(5, .3, speed, target, .5, 2.)
                self.assertAlmostEqual(ff, .5)
                self.assertEqual(velocity, 0.)
                self.assertGreater(kp, 0.)
                self.assertGreater(kd, 0.)
                self.assertLessEqual(abs(position - .3), .110001)
                self.assertLessEqual(abs(ff + kp * (position - .3) - kd * speed), 2.)

    def test_wrist_rejects_insufficient_headroom_at_new_speed_limit(self):
        with self.assertRaisesRegex(ValueError, "余量不足"):
            drive_probe_command(5, .3, .4, 3., .65, 2.)

    def test_release_retains_drive_damping_and_rejects_excess_speed(self):
        ff, (_, _, kp, kd) = drive_probe_command(5, .3, 0., 2., .1, 2., release=True)
        self.assertAlmostEqual(ff, .275)
        self.assertEqual(kp, 0.)
        self.assertGreater(kd, 0.)
        with self.assertRaisesRegex(ValueError, "速度"):
            drive_probe_command(5, .3, .401, 2., .1, 2.)
