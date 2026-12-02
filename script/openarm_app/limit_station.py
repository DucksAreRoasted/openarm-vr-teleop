import subprocess
import sys

from PySide6.QtCore import QObject, Property, QProcess, QProcessEnvironment, Signal, Slot
from PySide6.QtWidgets import QMessageBox
import yaml

from .services import ROOT, resolve_gravity_yaml
from calibrate_joint_zeros import REFERENCE, left_positive_stops, mirrored_stops, read_pair


KEYS = tuple(f"J{i}" for i in range(1, 8))


def read_reference(path):
    doc = yaml.safe_load(path.read_text())
    if (not isinstance(doc, dict) or doc.get("reference_side") != "right"
            or doc.get("angle_unit") != "deg" or doc.get("model") != "OpenArm V1"
            or doc.get("schema_version") != 1 or not isinstance(doc.get("joints"), dict)
            or set(doc["joints"]) != set(KEYS)):
        raise ValueError("文件不是 OpenArm V1 七轴右臂角度基准")
    for key, row in doc["joints"].items():
        if not isinstance(row, dict) or row.get("mirror_sign") != (1 if key == "J4" else -1):
            raise ValueError(f"{key} 镜像方向错误")
        if "stops_deg" not in row:
            raise ValueError(f"{key} 缺少挡点字段")
        if row["stops_deg"] is not None:
            read_pair(row["stops_deg"])
        if "left_target_stops_deg" in row:
            if (row["stops_deg"] is None or read_pair(row["left_target_stops_deg"]) !=
                    mirrored_stops(row["stops_deg"], row["mirror_sign"])):
                raise ValueError(f"{key} 左臂目标与右臂镜像不一致")
    return doc


def confirm(text):
    return QMessageBox.question(None, "限位标定", text) == QMessageBox.StandardButton.Yes


class LimitStation(QObject):
    log = Signal(str)
    changed = Signal()
    busyChanged = Signal()

    def __init__(self, parent):
        super().__init__(parent)
        self.worker = None
        self.notice = ""
        self.cancelled = False

    @Property(bool, notify=busyChanged)
    def busy(self):
        return self.worker is not None

    @Property(str, notify=changed)
    def status(self):
        return self.notice

    def start(self, action, left, right, prepare_can):
        if self.busy or action not in ("left", "right", "home"):
            return
        if not left or not right or left == right:
            self.notice = "请在电机参数页核对左右 CAN 接口"
            self.changed.emit()
            return
        try:
            if action == "home":
                first, last = right, left
                args = [right, left]
                prompt = "双臂将先右后左，各自移开约 5° 后回到硬件零位。"
            else:
                joints = read_reference(REFERENCE)["joints"]
                first = last = left if action == "left" else right
                if action == "left":
                    stops = left_positive_stops(joints)
                    prompt = "左臂将探测七轴并预览偏移。J4 两次探测正挡块，仅预览。"
                else:
                    stops = [read_pair(joints["J5"]["stops_deg"])[1]]
                    prompt = "右臂将探测七轴，定位后覆盖七轴硬件零位并回读。"
                args = [first, *(f"{v:.8f}" for v in stops)]
            if not confirm(f"{'、'.join(dict.fromkeys((first, last)))}　{prompt} 已确认托举、路径和急停？"):
                return
            prepare_can(first, last)
        except (OSError, ValueError, RuntimeError, yaml.YAMLError, subprocess.TimeoutExpired) as exc:
            self.notice = str(exc)
            self.log.emit(self.notice)
            self.changed.emit()
            return

        proc = QProcess(self)
        self.worker = proc
        self.cancelled = False
        self.notice = prompt
        self.preview = ""
        self.error = ""
        proc.setProcessChannelMode(QProcess.ProcessChannelMode.MergedChannels)
        proc.readyReadStandardOutput.connect(lambda: self.read(proc))
        proc.finished.connect(lambda code, status: self.finished(proc, action, code))
        proc.errorOccurred.connect(lambda err: self.failed(proc, action, err))
        env = QProcessEnvironment.systemEnvironment()
        env.insert("OPENARM_GRAVITY_YAML", str(resolve_gravity_yaml()))
        proc.setProcessEnvironment(env)
        proc.start("bash", ["-c", 'if [ -f /opt/ros/humble/setup.bash ]; then source /opt/ros/humble/setup.bash; fi; exec "$@"',
                            "limit-station", sys.executable, "-u", str(ROOT / "scripts/limit_station.py"), action, *args])
        self.busyChanged.emit()
        self.changed.emit()

    def read(self, proc):
        while proc.canReadLine():
            line = bytes(proc.readLine()).decode(errors="replace").strip()
            if not line or line.startswith("ANGLES "):
                continue
            fields = line.split()
            if fields[0] == "MIRROR_PREVIEW" and len(fields) == 8:
                self.preview = "左臂偏移预览（°）　" + "　".join(
                    f"J{i} {v}" for i, v in enumerate(fields[1:], 1))
                line = self.preview
            elif fields[0] == "ZEROED" and len(fields) == 2:
                line = f"右臂 J{fields[1]} 写零回读通过"
            if line.startswith("[ERROR]"):
                self.error = line
            self.notice = line
            self.log.emit(line)
        self.changed.emit()

    def failed(self, proc, action, error):
        if error == QProcess.ProcessError.FailedToStart:
            self.error = proc.errorString()
            self.finished(proc, action, -1)

    def finished(self, proc, action, code):
        if self.worker is not proc:
            return
        self.read(proc)
        if self.cancelled:
            self.notice = "限位标定已停止"
        elif code:
            self.notice = f"操作中止：{self.error or self.notice}"
        else:
            self.notice = {"left": self.preview, "right": "右臂七轴写零并回读完成",
                           "home": "双臂回零完成"}[action]
        self.log.emit(self.notice)
        self.worker = None
        proc.deleteLater()
        self.changed.emit()
        self.busyChanged.emit()

    @Slot()
    def stop(self):
        if self.worker is not None:
            self.cancelled = True
            self.worker.closeWriteChannel()
