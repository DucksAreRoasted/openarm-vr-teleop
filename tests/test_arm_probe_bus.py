import sys
import struct
import unittest
from pathlib import Path
from unittest.mock import Mock, call

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from run_arm_stop_probe import ArmBus, ProbeError, ProbeSpeed, cruise_target, left_zero_preview


class ProbeBusTests(unittest.TestCase):
    def setUp(self):
        self.arm = ArmBus.__new__(ArmBus)
        self.arm.joints = tuple(range(1, 8))
        self.arm.params = [(12.5, 30., 10., 0)] * 7
        self.arm.send = Mock()

    def test_isolated_j5_never_addresses_other_axes(self):
        self.arm.joints = (5,)
        self.arm.params = [self.arm.params[4]]
        self.arm.bus = Mock()
        self.arm.bus.recv.return_value = struct.pack("=IB3x8s", 21, 8, bytes([21]) + bytes(7))
        self.arm.frame([.1], enabled=True, local_loops={0: (0., 0., 8., .45)})
        self.arm.drive_state(0xfd)
        self.assertEqual([entry.args[0] for entry in self.arm.send.call_args_list], [5, 5])

    def test_bad_last_torque_rejected_before_first_send(self):
        for invalid in (float("nan"), 2.1):
            with self.assertRaises(ProbeError):
                self.arm.frame(np.array([0.] * 6 + [invalid]), enabled=True)
        self.arm.send.assert_not_called()

    def test_disable_attempts_every_joint_on_partial_send_failure(self):
        self.arm.send.side_effect = [OSError("CAN write failed")] + [None] * 6
        with self.assertRaises(OSError):
            self.arm.drive_state(0xfd)
        self.assertEqual(self.arm.send.call_args_list,
                         [call(j, bytes([255] * 7 + [253])) for j in range(1, 8)])

    def test_local_pd_is_encoded_only_for_selected_joint(self):
        self.arm.bus = Mock()
        self.arm.bus.recv.side_effect = [
            struct.pack("=IB3x8s", 16 + j, 8, bytes([16 + j]) + bytes(7)) for j in range(1, 8)
        ]
        self.arm.frame(np.zeros(7), enabled=True, local_loops={0: (-0.25, -0.015, 16, 5)})
        selected = self.arm.send.call_args_list[0].args[1]
        self.assertEqual(int.from_bytes(selected[:2], "big"), round((1 - 0.25 / 12.5) * 65535 / 2))
        self.assertEqual(((selected[3] & 15) << 8) | selected[4], int(16 * 4095 / 500))
        self.assertEqual((selected[5] << 4) | (selected[6] >> 4), 4095)
        for sent in self.arm.send.call_args_list[1:]:
            _, payload = sent.args
            self.assertEqual((payload[3] & 15, payload[4], payload[5], payload[6] >> 4), (0, 0, 0, 0))

    def test_instantaneous_and_encoder_velocity_are_checked_independently(self):
        monitor = ProbeSpeed()
        for i in range(6):
            monitor.update(i * .01, i * .00015, .015, 4)
        self.assertAlmostEqual(monitor.update(.06, .0009, .149, 4), .015)
        self.assertAlmostEqual(monitor.update(.07, .00105, .015, 4), .015)
        with self.assertRaises(ProbeError):
            monitor.update(.08, .0012, .205, 4)
        monitor = ProbeSpeed()
        for i in range(3):
            monitor.update(i * .01, i * .0017, .17, 4)
        with self.assertRaises(ProbeError):
            monitor.update(.03, .0051, .17, 4)

    def test_j1_cruise_allows_isolated_spike_but_not_sustained_or_higher_speed(self):
        monitor = ProbeSpeed()
        monitor.update(0., 0., -.11, 1, .12, cruise_spike=True)
        monitor.update(.01, -.0011, -.2527, 1, .12, cruise_spike=True)
        monitor.update(.02, -.0022, -.11, 1, .12, cruise_spike=True)
        for tick in (.03, .04, .05):
            monitor.update(tick, -.11 * tick, -.18, 1, .12, cruise_spike=True)
        with self.assertRaises(ProbeError):
            monitor.update(.06, -.0066, -.18, 1, .12, cruise_spike=True)
        with self.assertRaises(ProbeError):
            ProbeSpeed().update(0., 0., -.49, 1, .12, cruise_spike=True)
        with self.assertRaises(ProbeError):
            ProbeSpeed().update(0., 0., -.2088, 1, .12)

    def test_left_preview_detects_offset_and_rejects_incompatible_travel(self):
        reference = {"stops_deg": [-77.5, 200.0], "mirror_sign": -1}
        result = left_zero_preview(1, [-199.75, 77.75], reference)
        self.assertEqual(result["status"], "candidate")
        self.assertAlmostEqual(result["left_zero_at_deg"], .25)
        result = left_zero_preview(1, [-199.75, 78.5], reference)
        self.assertEqual(result["status"], "span_mismatch")
        self.assertNotIn("left_zero_at_deg", result)
        result = left_zero_preview(1, [-199.75, 77.75], {"stops_deg": None, "mirror_sign": -1})
        self.assertEqual(result["status"], "missing_measurement")

    def test_cruise_brakes_to_original_probe_speed(self):
        self.assertAlmostEqual(cruise_target(.015, .165, 2), .165)
        self.assertAlmostEqual(cruise_target(.030, .195, 2), .195)
        self.assertAlmostEqual(cruise_target(.015, .165, 0), .015)
        self.assertLess(cruise_target(.015, .165, .04), .1)
