"""Offscreen smoke test for the QML operator console."""

import os
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("QSG_RHI_BACKEND", "software")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "script"))

try:
    from PySide6.QtWidgets import QApplication
    from openarm_app.main_window import ConsoleController, create_engine
    QT_AVAILABLE = True
except ImportError:
    QT_AVAILABLE = False


@unittest.skipUnless(QT_AVAILABLE, "PySide6 required")
class ConsoleQmlTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_shell_pages_mode_lock_and_collapsed_log(self):
        from PySide6.QtCore import QSettings
        with tempfile.TemporaryDirectory() as directory:
            settings = QSettings(str(Path(directory) / "settings.ini"), QSettings.Format.IniFormat)
            self._run_shell(settings)

    def test_joint_jog_missing_can_stays_idle(self):
        from PySide6.QtCore import QObject
        from openarm_app.joint_jog import JointJog

        parent = QObject()
        jog = JointJog(parent)
        with patch("openarm_app.joint_jog.subprocess.run", return_value=Mock(stdout="[]")), \
             patch.object(jog._proc, "start") as start:
            jog.start("right", "can1", "can0")
        start.assert_not_called()
        self.assertFalse(jog.busy)
        self.assertFalse(jog.ready)
        self.assertIn("未发现 CAN 接口 can0", jog.message)

    def test_home_status_follows_complete_controller_events(self):
        with tempfile.TemporaryDirectory() as directory:
            console = ConsoleController()
            try:
                console.log_path = Path(directory) / "controller.log"
                with patch.object(console, "_mode", return_value="zerog"):
                    console.log_path.write_text("[drag-teach] 前往起手姿势 trajectory.csv 时长 17 s\n"
                                                "[drag-teach] 等待起手姿势到位：右 J3 距目标 3°\n"
                                                "[drag-teach] 已到达起")
                    console._refresh_log()
                    self.assertIn("右 J3", console.statusText)
                    with console.log_path.open("a") as log:
                        log.write("手姿势，点开始录制后松开。\n")
                    console._refresh_log()
                    self.assertEqual(console.statusText, "已到达起手姿势")
                    console._set_status("正在前往起手姿势…")
                    with console.log_path.open("a") as log:
                        log.write("[zero-g] drag_friction=unavailable\n")
                    console._refresh_log()
                    self.assertEqual(console.statusText, "正在前往起手姿势…")
            finally:
                console.close()

    def test_drag_friction_uses_controller_ack(self):
        with tempfile.TemporaryDirectory() as directory, patch(
            "openarm_app.main_window.send_record"
        ) as send:
            console = ConsoleController()
            try:
                console.log_path = Path(directory) / "controller.log"
                with patch.object(console, "_mode", return_value="zerog"), patch.object(
                    console, "_running", return_value=True
                ):
                    console.setDragFriction(True)
                    send.assert_not_called()
                    console.log_path.write_text("[zero-g] drag_friction=off\n")
                    console._refresh_log()
                    console.setDragFriction(True)
                    send.assert_called_once_with("friction,on")
                    self.assertEqual(console.dragFrictionState, "off")
                    with console.log_path.open("a") as log:
                        log.write("[zero-g] drag_friction=rising\n[zero-g] drag_friction=on\n")
                    console._refresh_log()
                    self.assertEqual(console.dragFrictionState, "on")
                    console.setDragFriction(False)
                    send.assert_called_with("friction,off")
            finally:
                console.close()

    def test_friction_preview_then_confirmed_write(self):
        from PySide6.QtCore import QSettings
        from PySide6.QtWidgets import QMessageBox
        with tempfile.TemporaryDirectory() as directory:
            settings = QSettings(str(Path(directory) / "settings.ini"), QSettings.Format.IniFormat)
            with patch("openarm_app.main_window.local_ip", return_value="127.0.0.1"), \
                 patch("openarm_app.main_window.list_usb_cameras", return_value=[]), \
                 patch("openarm_app.main_window.QSettings", return_value=settings):
                console = ConsoleController()
            try:
                preview = ("FRICTION_LOG_PATH=/tmp/friction_x.csv\n"
                           "[left] J4: Fc 0.400 → 0.330  Fv 0.0301 → 0.0250\n"
                           "[right] J4: 保留 Fc 0.400 Fv 0.0301  [warn] 过大")
                with patch("openarm_app.main_window.QMessageBox.question",
                           return_value=QMessageBox.StandardButton.Yes) as question, \
                     patch("openarm_app.main_window.run_friction_write",
                           return_value=(True, "已写入")) as write, \
                     patch("openarm_app.main_window.QMessageBox.information"):
                    console._friction_done(False, True, preview)
                    self.assertIn("J4", question.call_args.args[2])
                    for _ in range(50):
                        self.app.processEvents()
                        if write.called and not console._configuration_busy:
                            break
                        time.sleep(0.02)
                    self.assertEqual(write.call_args.args[0], Path("/tmp/friction_x.csv"))
                with patch("openarm_app.main_window.QMessageBox.warning") as warning, \
                     patch("openarm_app.main_window.run_friction_write") as write:
                    console._friction_done(False, True, "FRICTION_LOG_PATH=/tmp/f.csv\n[warn] 没有关节通过检查")
                    warning.assert_called_once()
                    write.assert_not_called()
            finally:
                console.close()

    def test_accessory_preview_confirms_before_saving_selected_side(self):
        from PySide6.QtCore import QSettings
        from PySide6.QtWidgets import QMessageBox
        from lib.accessory_gravity_fit import AccessoryFit
        from lib.gravity_yaml_io import load_params, write_params

        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            config = folder / "gravity.yaml"
            write_params(config, {"right_wrist_camera_kg": 0.22,
                                  "left_wrist_camera_present": False})
            settings = QSettings(str(folder / "settings.ini"), QSettings.Format.IniFormat)
            with patch("openarm_app.main_window.resolve_gravity_yaml", return_value=config), \
                 patch("openarm_app.main_window.local_ip", return_value="127.0.0.1"), \
                 patch("openarm_app.main_window.list_usb_cameras", return_value=[]), \
                 patch("openarm_app.main_window.QSettings", return_value=settings):
                console = ConsoleController()
                try:
                    setup = console._accessory_setup("left")
                    console._accessory_samples["left", False] = (setup, folder / "bare.csv")
                    console._accessory_samples["left", True] = (setup, folder / "mounted.csv")
                    result = AccessoryFit(0.18, (0.01, 0.08, 0.05), 18, 7, 0.3, 0.02)
                    updates = {"left_wrist_camera_kg": 0.18, "left_wrist_camera_present": True,
                               "left_gravity_scale": [1.03] * 7}
                    report = [{"joint": 1, "accepted": True, "validation_before": 0.1,
                               "validation_candidate": 0.02}]
                    with patch("openarm_app.main_window.prepare_accessory_refinement",
                               return_value=(result, updates, report)), \
                         patch("openarm_app.main_window.threading.Thread",
                               side_effect=lambda target, args, **kw: type("Inline", (), {
                                   "start": staticmethod(lambda: target(*args))
                               })()), \
                         patch("openarm_app.main_window.QMessageBox.question") as question:
                        question.return_value = QMessageBox.StandardButton.No
                        console.previewAccessory("left")
                        self.assertIn("180.0 g", question.call_args.args[2])
                        self.assertEqual(config.read_bytes(), setup.original)
                        question.return_value = QMessageBox.StandardButton.Yes
                        console.previewAccessory("left")
                    params = load_params(config)
                    self.assertEqual(params["left_wrist_camera_kg"], 0.18)
                    self.assertEqual(params["right_wrist_camera_kg"], 0.22)
                    self.assertTrue(params["left_wrist_camera_present"])
                    self.assertEqual(params["left_gravity_scale"], [1.03] * 7)
                    console.setAccessoryPresent("left", False)
                    self.assertFalse(load_params(config)["left_wrist_camera_present"])
                finally:
                    console.close()

    def _item_texts(self, item):
        import shiboken6
        seen = set()
        found = []

        def identity(obj):
            pointer = shiboken6.getCppPointer(obj)
            return pointer[0] if pointer else id(obj)

        def walk(obj):
            if obj is None:
                return
            key = identity(obj)
            if key in seen:
                return
            seen.add(key)
            value = obj.property("text") if hasattr(obj, "property") else None
            if isinstance(value, str) and value:
                found.append(value)
            for child in obj.children():
                walk(child)

        walk(item)
        return found

    def _run_shell(self, settings):
        with patch("openarm_app.main_window.local_ip", return_value="127.0.0.1"), \
             patch("openarm_app.main_window.list_usb_cameras", return_value=[]), \
             patch("openarm_app.main_window.QSettings", return_value=settings):
            console = ConsoleController()
        engine, console = create_engine(console)
        self.app.processEvents()
        try:
            self.assertTrue(engine.rootObjects(), "QML console failed to load")
            self.assertFalse(console.logExpanded)
            console.setPage("capture")
            self.assertEqual(console.page, "capture")
            console.setPage("gravity")
            self.assertEqual(console.page, "gravity")
            console.setPage("data")
            self.assertEqual(console.page, "data")
            console.setPage("replay")
            with patch.object(console.limitStation, "start") as connect, patch.object(console.limitStation, "stop") as stop:
                console.setPage("limits")
                self.assertEqual(console.page, "limits")
                connect.assert_not_called()
                self.assertFalse(console.limitStation.busy)
                console.setPage("motors")
                stop.assert_called_once()
            console.setPage("teach")
            self.assertEqual(console.page, "teach")
            console.setPage("shape")
            self.assertEqual(console.page, "teach")
            self.app.processEvents()
            root = engine.rootObjects()[0]
            from PySide6.QtCore import QObject
            replay = root.findChild(QObject, "replayPage")
            self.assertIsNotNone(replay)
            self.assertIsNone(root.findChild(QObject, "trajectoryPage"))
            replay_text = "\n".join(self._item_texts(replay))
            window_text = "\n".join(self._item_texts(root))
            self.assertNotIn("肩前固定轨迹", replay_text)
            self.assertNotIn("利萨如", window_text)
            self.assertIn("实时关节角度", window_text)
            jog_controls = root.findChild(QObject, "jointJogControls")
            self.assertIsNotNone(jog_controls)
            self.assertEqual(jog_controls.property("count"), 7)
            self.assertIsNone(root.findChild(QObject, "jointJogSelection"))
            self.assertFalse(console.jointJog.ready)
            self.assertIsNone(root.findChild(QObject, "armStopProbeCard"))
            console.setPage("motors")
            with patch.object(console.jointJog, "start") as start:
                console.startJointJog("left", True, 0)
                start.assert_not_called()
                console.startJointJog("left", True, 5)
                start.assert_called_once_with("left", console._left_can.strip(), console._right_can.strip(), 5)
            profile = root.findChild(QObject, "calibrationProfile")
            self.assertIsNotNone(profile)
            for label in ("采集无相机", "采集有相机", "预览附件与微调"):
                self.assertNotIn(label, window_text)
            for label in ("左臂已装相机", "右臂已装相机"):
                self.assertIn(label, window_text)
            self.assertEqual(profile.property("currentIndex"), 0)
            with patch.object(console, "_auto_calib_gravity") as start:
                console.autoCalib()
                start.assert_called_with("quick")
                console.autoCalib("full")
                start.assert_called_with("full")
            for label in ("拖动示教", "VR录制", "遥操数据管理", "遥操数据回放", "电机参数"):
                self.assertIn(label, window_text)
            console.setPage("teleop")
            console.setMode("real")
            self.assertEqual(console.mode, "real")
            console.proc = Mock()
            console.proc.poll.return_value = None
            console._apply_record_state()
            self.assertTrue(console.running)
            console.setMode("sim")
            self.assertEqual(console.mode, "real")
            self.assertFalse(console.canStart)
            self.assertTrue(console.canStop)
        finally:
            console.proc = None
            console.close()
            for root in engine.rootObjects():
                root.close()
