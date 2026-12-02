import os
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "script"))
try:
    from PySide6.QtWidgets import QApplication
    from openarm_app.limit_station import LimitStation
    from limit_station import restore_timeouts, write_all_zeros, write_zero
except ImportError:
    LimitStation = None


@unittest.skipIf(LimitStation is None, "需要控制台依赖")
class LimitStationTests(unittest.TestCase):
    def setUp(self):
        self.app = QApplication.instance() or QApplication([])
        self.station = LimitStation(None)

    def test_buttons_dispatch_only_requested_action(self):
        for action in ("right", "left", "home"):
            station = LimitStation(None)
            with patch("openarm_app.limit_station.confirm", return_value=True), patch(
                    "openarm_app.limit_station.QProcess") as factory:
                prepare = Mock()
                station.start(action, "can1", "can0", prepare)
                proc = factory.return_value
                args = proc.start.call_args.args[1]
                tail = args[args.index(action):]
                if action == "home":
                    self.assertEqual(tail, ["home", "can0", "can1"])
                elif action == "left":
                    self.assertEqual(tail[:2], ["left", "can1"])
                    self.assertEqual(len(tail), 9)
                    self.assertGreater(float(tail[5]), 130)  # J4 positive stop
                    prepare.assert_called_once_with("can1", "can1")
                else:
                    self.assertEqual(tail[:2], ["right", "can0"])
                    prepare.assert_called_once_with("can0", "can0")
                station.stop()
                proc.closeWriteChannel.assert_called_once()

    def test_cancel_before_start_does_not_open_can(self):
        prepare = Mock()
        with patch("openarm_app.limit_station.confirm", return_value=False):
            self.station.start("right", "can1", "can0", prepare)
        prepare.assert_not_called()
        self.assertFalse(self.station.busy)

    def test_preview_finishes_with_offsets_visible(self):
        proc = self.station.worker = Mock()
        proc.canReadLine.side_effect = [True, False]
        proc.readLine.return_value = b"MIRROR_PREVIEW 1 2 3 4 5 6 7\n"
        self.station.finished(proc, "left", 0)
        self.assertIn("J4 4", self.station.status)
        self.assertFalse(self.station.busy)

    def test_restore_only_unset_watchdogs_and_check_readback(self):
        arm = Mock(params=[(10, 20, 30, 1234), (10, 20, 30, 0)])
        with patch("limit_station.Encoder") as encoder:
            encoder.return_value.parameter.return_value = 0
            with self.assertRaisesRegex(ValueError, "J2 TIMEOUT"):
                restore_timeouts(Mock(), arm)
            self.assertEqual(arm.params[1][3], 0)
            encoder.return_value.parameter.return_value = 2000
            restore_timeouts(Mock(), arm)
            self.assertEqual([p[3] for p in arm.params], [1234, 2000])
            arm.send.assert_called_with(0x7ff, bytes.fromhex("02 00 55 09 d0 07 00 00"))
            arm.send.reset_mock()
            restore_timeouts(Mock(), arm)
            arm.send.assert_not_called()

    def test_worker_logs_verified_axes_and_preserves_abort_reason(self):
        logs = []
        self.station.log.connect(logs.append)
        proc = self.station.worker = Mock()
        proc.canReadLine.side_effect = [True, True, False]
        proc.readLine.side_effect = [b"ZEROED 1\n", b"[ERROR] J2 readback failed\n"]
        self.station.finished(proc, "right", 1)
        self.assertIn("J1 写零回读通过", logs[0])
        self.assertIn("[ERROR] J2 readback failed", logs[1])
        self.assertIn("J2 readback failed", self.station.status)

    def test_batch_checks_last_axis_before_first_write(self):
        encoders = [Mock(joint=j) for j in range(1, 8)]
        for enc in encoders:
            enc.stable_angle.return_value = 0.
        encoders[-1].stable_angle.return_value = 1.
        bus = Mock()
        with patch("limit_station.Encoder", side_effect=encoders), self.assertRaisesRegex(ValueError, "J7"):
            write_all_zeros(bus, [0.] * 7, cancel=lambda: None)
        bus.send.assert_not_called()

    def test_failed_batch_preserves_verified_progress(self):
        encoders = [Mock(joint=j) for j in range(1, 8)]
        for enc in encoders:
            enc.stable_angle.return_value = 0.
        encoders[1].stable_angle.side_effect = [0., 0., .8]
        bus = Mock()
        with patch("limit_station.Encoder", side_effect=encoders), patch("limit_station.time.sleep"):
            with self.assertRaisesRegex(ValueError, "J2.*已回读通过：J1"):
                write_all_zeros(bus, [0.] * 7, cancel=lambda: None)
        self.assertEqual(bus.send.call_count, 2)

    def test_zero_requires_alignment_and_verifies_readback(self):
        bus, encoder = Mock(), Mock(joint=3)
        encoder.stable_angle.return_value = 4
        with self.assertRaises(ValueError):
            write_zero(bus, encoder, 2)
        bus.send.assert_not_called()
        encoder.stable_angle.side_effect = [2, .8]
        with patch("limit_station.time.sleep"), self.assertRaises(ValueError):
            write_zero(bus, encoder, 2)
        bus.send.assert_called_once()
