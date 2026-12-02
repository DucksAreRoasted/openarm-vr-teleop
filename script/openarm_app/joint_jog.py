"""Qt process bridge for single-arm joint position adjustment."""

import json
from math import degrees, isfinite, radians
import subprocess

from PySide6.QtCore import QObject, Property, QProcess, QProcessEnvironment, QTimer, Signal, Slot

from .services import ROOT, resolve_gravity_yaml


class JointJog(QObject):
    busyChanged = Signal()
    changed = Signal()
    log = Signal(str)

    def __init__(self, parent: QObject):
        super().__init__(parent)
        self._proc = QProcess(self)
        self._proc.setProcessChannelMode(QProcess.ProcessChannelMode.MergedChannels)
        self._proc.readyReadStandardOutput.connect(self._read_output)
        self._proc.finished.connect(self._finished)
        self._proc.errorOccurred.connect(self._process_error)
        self._timer = QTimer(self)
        self._timer.setInterval(100)
        self._timer.timeout.connect(self._send)
        self._busy = False
        self._ready = False
        self._stopping = False
        self._message = "选择手臂并开始调试"
        self._limits = {}
        self._rows = []
        self._pending = None
        self._buffer = bytearray()

    @Property(bool, notify=busyChanged)
    def busy(self):
        return self._busy

    @Property(bool, notify=changed)
    def ready(self):
        return self._ready

    @Property(str, notify=changed)
    def message(self):
        return self._message

    @Property("QVariantList", notify=changed)
    def rows(self):
        return self._rows

    def start(self, side: str, left: str, right: str, joint: int = 0):
        if self._busy:
            return
        interface = left if side == "left" else right
        try:
            result = subprocess.run(
                ["ip", "-details", "-json", "link", "show", "type", "can"],
                capture_output=True, text=True, check=True, timeout=1,
            )
            link = next(
                (item for item in json.loads(result.stdout) if item["ifname"] == interface),
                None,
            )
        except (OSError, subprocess.SubprocessError, ValueError) as error:
            self._show_start_error(f"无法检查 CAN 接口 {interface}：{error}")
            return
        if link is None:
            self._show_start_error(f"未发现 CAN 接口 {interface}，请检查 USB-CAN 适配器连接")
            return
        if "UP" not in link.get("flags", []):
            self._show_start_error(f"CAN 接口 {interface} 未启用，可先通过「读取电机参数」配置 CAN")
            return
        if link.get("linkinfo", {}).get("info_data", {}).get("state") == "BUS-OFF":
            self._show_start_error(f"CAN 接口 {interface} 处于 BUS-OFF，请检查总线连接后重新配置 CAN")
            return
        env = QProcessEnvironment.systemEnvironment()
        env.insert("OPENARM_LEFT_FOLLOWER_CAN", left)
        env.insert("OPENARM_RIGHT_FOLLOWER_CAN", right)
        env.insert("OPENARM_GRAVITY_YAML", str(resolve_gravity_yaml()))
        self._proc.setProcessEnvironment(env)
        self._proc.setWorkingDirectory(str(ROOT))
        self._limits.clear()
        self._rows = []
        self._buffer.clear()
        self._pending = None
        self._busy = True
        self._stopping = False
        self._message = "正在启动并读取实测角度…"
        self.changed.emit()
        self.busyChanged.emit()
        args = [str(ROOT / "scripts/run_gravity_calib.sh"), "--joint-jog", side]
        if joint:
            args.append(str(joint))
        self._proc.start("bash", args)

    def _show_start_error(self, message: str):
        self._message = message
        self.log.emit(f"[ERROR] {message}")
        self.changed.emit()

    @Slot()
    def stop(self):
        if not self._busy or self._stopping:
            return
        was_ready = self._ready
        self._ready = False
        self._stopping = True
        self._timer.stop()
        self._pending = None
        self._message = "正在停止关节调试…"
        self._proc.closeWriteChannel()
        if not was_ready:
            self._proc.terminate()
        self.changed.emit()

    @Slot(int, float)
    def setTarget(self, joint: int, degrees: float):
        if self._ready and joint in self._limits and isfinite(degrees):
            self._pending = (joint, radians(degrees))

    def _send(self):
        if not self._ready or self._proc.bytesToWrite():
            return
        command = "ping\n"
        if self._pending is not None:
            joint, value = self._pending
            self._pending = None
            command = f"set {joint} {value:.9f}\n"
        self._proc.write(command.encode("ascii"))

    def _read_output(self):
        self._buffer.extend(self._proc.readAllStandardOutput().data())
        while b"\n" in self._buffer:
            raw, _, self._buffer = self._buffer.partition(b"\n")
            line = raw.decode(errors="replace").strip()
            fields = line.split()
            if len(fields) == 4 and fields[0] == "JOG_LIMIT":
                self._limits[int(fields[1])] = tuple(degrees(float(v)) for v in fields[2:])
            elif len(fields) == 15 and fields[0] == "JOG_STATE" and not self._stopping:
                positions = [degrees(float(v)) for v in fields[1:]]
                self._rows = [
                    dict(lower=self._limits[j][0], upper=self._limits[j][1],
                         actual=positions[j], target=positions[j + 7]) if j in self._limits else None
                    for j in range(7)
                ]
                if not self._ready:
                    self._ready = True
                    self._message = "已使能，拖动滑块调整关节"
                    self._timer.start()
                self.changed.emit()
            elif line and not line.startswith("JOG_"):
                self.log.emit(line)

    def _finished(self, code, _status):
        self._read_output()
        self._reset("调试已停止" if self._stopping or code == 0 else "调试中止，详见日志")

    def _process_error(self, error):
        if error == QProcess.ProcessError.FailedToStart:
            self.log.emit(self._proc.errorString())
            self._reset("调试进程启动失败")

    def _reset(self, message):
        self._timer.stop()
        self._ready = False
        self._busy = False
        self._stopping = False
        self._pending = None
        self._message = message
        self.changed.emit()
        self.busyChanged.emit()
