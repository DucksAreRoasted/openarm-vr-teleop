"""Console process bridge for one-axis mechanical stop measurement."""
import sys

from PySide6.QtCore import QObject, Property, QProcess, QProcessEnvironment, Signal, Slot

from .services import ROOT, resolve_gravity_yaml


class ArmStopProbe(QObject):
    changed = Signal()
    busyChanged = Signal()
    log = Signal(str)

    def __init__(self, parent):
        super().__init__(parent)
        self._proc = QProcess(self)
        self._proc.setProcessChannelMode(QProcess.ProcessChannelMode.MergedChannels)
        self._proc.started.connect(self._started)
        self._proc.readyReadStandardOutput.connect(self._read)
        self._proc.finished.connect(self._finished)
        self._proc.errorOccurred.connect(self._error)
        self._buffer = bytearray()
        self._busy = self._stopping = self._saved_reference = False
        self._manual_step = self._angle = ""
        self._manual = False
        self._axis = ""
        self._start_line = ""
        self._review = ""
        self._result = ""
        self._preview = ""
        self._message = "选择手臂和关节后开始测量"

    @Property(bool, notify=busyChanged)
    def busy(self):
        return self._busy

    @Property(bool, notify=changed)
    def reviewing(self):
        return bool(self._review)

    @Property(str, notify=changed)
    def resultPath(self):
        return self._result

    @Property(str, notify=changed)
    def message(self):
        return self._message

    @Slot(result=bool)
    def hasRightJ1Checkpoint(self):
        return self._checkpoint() is not None

    @staticmethod
    def _checkpoint():
        paths = (ROOT / "recordings" / "joint_stops").glob("right-J1-*-negative.yaml")
        return max(paths, default=None)

    @Property(str, notify=changed)
    def manualStep(self):
        return self._manual_step

    @Property(str, notify=changed)
    def angle(self):
        return self._angle

    @Slot()
    def captureStep(self):
        if self._manual_step and not self._stopping:
            self._manual_step = ""
            self._proc.write(b"CAPTURE\n")
            self.changed.emit()

    def start(self, side, axis, left, right, cruise, fold, resume, slow_sector, manual=False):
        checkpoint = self._checkpoint() if resume else None
        if resume and checkpoint is None:
            self._message = "未找到右 J1 负端复测记录"
            self.changed.emit()
            return
        probe = ROOT / "scripts" / "run_arm_stop_probe.py"
        args = [sys.executable, "-u", str(probe), side, "--axis", str(axis), "--drive"]
        if cruise:
            args.append("--cruise")
        if fold:
            args += ["--fold-deg", "45"]
        if resume:
            args += ["--resume-negative", str(checkpoint)]
        if slow_sector:
            args += ["--slow-sector-deg", "36", "60"]
        self._manual = manual
        self._manual_step = self._angle = ""
        if manual:
            args = [sys.executable, "-u", str(ROOT / "scripts" / "capture_joint_stops.py"),
                    side, "--joint", str(axis), "--gui", "--interface", right if side == "right" else left]
            if side == "left":
                folder = ROOT / "recordings" / "joint_stops"
                folder.mkdir(parents=True, exist_ok=True)
                args += ["--left-record", str(folder / "left-manual.yaml"), "--max-span-mismatch-deg", "0.5"]
        env = QProcessEnvironment.systemEnvironment()
        env.insert("OPENARM_LEFT_FOLLOWER_CAN", left)
        env.insert("OPENARM_RIGHT_FOLLOWER_CAN", right)
        env.insert("OPENARM_GRAVITY_YAML", str(resolve_gravity_yaml()))
        self._proc.setWorkingDirectory(str(ROOT))
        self._proc.setProcessEnvironment(env)
        self._axis = f"J{axis}"
        self._start_line = f"{side} {self._axis}\n"
        self._buffer.clear()
        self._review = self._result = self._preview = ""
        self._saved_reference = self._stopping = False
        self._busy = True
        self._message = f"正在启动 {self._axis} 实机测量"
        self.busyChanged.emit()
        self.changed.emit()
        shell = 'if [ -f /opt/ros/humble/setup.bash ]; then source /opt/ros/humble/setup.bash; fi; exec "$@"'
        self._proc.start("bash", ["-c", shell, "openarm-stop-probe", *args])

    def _started(self):
        if self._stopping:
            self._proc.terminate()
        elif not self._manual:
            self._proc.write(self._start_line.encode("ascii"))

    @Slot(bool)
    def finishReview(self, accept):
        if not self._review or self._stopping:
            return
        self._proc.write((f"CONFIRM {self._review}\n" if accept else "\n").encode("ascii"))
        self._review = ""
        self.changed.emit()

    @Slot()
    def stop(self):
        if self._busy and not self._stopping:
            self._stopping = True
            self._review = ""
            self._message = "正在停止并等待驱动失能"
            self.changed.emit()
            self._proc.terminate()

    def _read(self, final=False):
        self._buffer.extend(self._proc.readAllStandardOutput().data())
        if final and self._buffer and not self._buffer.endswith(b"\n"):
            self._buffer.extend(b"\n")
        while b"\n" in self._buffer:
            raw, _, self._buffer = self._buffer.partition(b"\n")
            line = raw.decode(errors="replace").strip()
            if line.startswith("MANUAL_STEP ") and not self._stopping:
                self._manual_step = line.removeprefix("MANUAL_STEP ")
                self._message = self._manual_step
            elif line.startswith("MANUAL_ANGLE "):
                self._angle = line.removeprefix("MANUAL_ANGLE ")
            elif line.startswith("PROBE_RESULT "):
                self._result = line.removeprefix("PROBE_RESULT ")
            elif line.startswith("PROBE_LEFT_ZERO "):
                self._preview = line.removeprefix("PROBE_LEFT_ZERO ")
                self.log.emit(self._preview)
            elif line == f"PROBE_REVIEW {self._axis}" and not self._stopping:
                self._review = self._axis
                self._message = "两端已测完并失能，等待现场确认挡块"
            elif line == f"PROBE_REFERENCE {self._axis}":
                self._saved_reference = True
            elif line:
                self.log.emit(line)
                if (self._manual or line.startswith(("J", "探测结束"))) and not self._review and not self._stopping:
                    self._message = line.split("：")[-1] if "输入接口及轴号" in line else line
        self.changed.emit()

    def _finished(self, code, status):
        self._read(final=True)
        if self._stopping:
            message = "扫描已停止，详见日志"
        elif self._manual:
            message = self._message
        elif code or status != QProcess.ExitStatus.NormalExit:
            message = self._message if self._message.startswith("探测结束") else "扫描中止，详见日志"
        elif self._saved_reference:
            message = "已写入右臂限位基准"
        elif self._preview:
            message = self._preview
        else:
            message = "候选挡点已保存"
        self._reset(message)

    def _error(self, error):
        if error == QProcess.ProcessError.FailedToStart:
            self.log.emit(self._proc.errorString())
            self._reset("实机扫描启动失败")

    def _reset(self, message):
        self._manual_step = self._angle = ""
        self._message = message
        self._review = ""
        self._busy = self._stopping = False
        self.changed.emit()
        self.busyChanged.emit()
