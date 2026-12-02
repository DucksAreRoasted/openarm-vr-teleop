"""Read a supported, de-energized joint at independently witnessed hard stops.

Run --check for a read-only connectivity check. Capture one axis at a time.
The operator must support the mechanism and observe the physical stop before
confirming a measurement. This tool sends only parameter and state queries.
"""
import argparse
import fcntl
import math
import os
from pathlib import Path
import select
import socket
import statistics
import struct
import sys
import tempfile
import time
from datetime import datetime, timezone

import yaml

from calibrate_joint_zeros import REFERENCE, compare


class Encoder:
    def __init__(self, bus, joint):
        self.bus = bus
        self.joint = joint
        self.scale = self.parameter(21, "<f")
        if not math.isfinite(self.scale) or self.scale <= 0:
            raise ValueError("驱动器 PMAX 无效")

    def query(self, operation, register=0):
        frame = bytes((self.joint, 0, operation, register, 0, 0, 0, 0))
        self.bus.send(struct.pack("=IB3x8s", 0x7ff, 8, frame))
        deadline = time.monotonic() + 0.3
        while time.monotonic() < deadline:
            self.bus.settimeout(max(0.001, deadline - time.monotonic()))
            raw = self.bus.recv(72)
            can_id, size = struct.unpack_from("=IB", raw)
            payload = raw[8:16]
            if can_id != self.joint + 16 or size != 8:
                continue
            if operation == 0x33 and payload[:4] == frame[:4]:
                return payload
            if operation == 0xcc and payload[0] & 15 == self.joint:
                if payload[0] >> 4:
                    raise ValueError("关节已使能或报告故障，中止被动采集")
                return payload
        raise TimeoutError("未收到所选电机的反馈")

    def parameter(self, register, fmt):
        return struct.unpack(fmt, self.query(0x33, register)[4:])[0]

    def angle(self):
        raw = int.from_bytes(self.query(0xcc)[1:3], "big")
        return math.degrees((2 * raw / 65535 - 1) * self.scale)

    def stable_angle(self):
        angles = []
        for _ in range(10):
            angles.append(self.angle())
            time.sleep(0.025)
        if max(angles) - min(angles) > 0.1:
            raise ValueError("采样期间角度不稳定")
        return round(statistics.median(angles), 3)


def capture(encoder, direction, gui=False):
    def confirm(prompt):
        if not gui:
            input(prompt)
            return
        print("MANUAL_STEP " + prompt, flush=True)
        while not select.select([sys.stdin], [], [], .2)[0]:
            print(f"MANUAL_ANGLE {encoder.angle():+.2f}°", flush=True)
        if sys.stdin.readline() != "CAPTURE\n":
            raise ValueError("手动采集已取消")

    label = "正向" if direction > 0 else "负向"
    confirm(f"确认已接触{label}机械挡块并稳住后，确认采集：")
    first = encoder.stable_angle()
    confirm(f"已读到 {first:.3f}°。离开挡块至少 3°，稳住后确认：")
    retreat = encoder.stable_angle()
    if direction * (first - retreat) < 3:
        raise ValueError("未确认沿正确方向离开挡块")
    confirm(f"再次确认接触同一{label}机械挡块并稳住，确认：")
    repeat = encoder.stable_angle()
    if abs(first - repeat) > 0.5:
        raise ValueError(f"两次挡点不一致：{first}°、{repeat}°")
    return [first, repeat]


def write_yaml(path, document):
    with tempfile.NamedTemporaryFile(dir=path.parent, mode="w", delete=False) as stream:
        temp = Path(stream.name)
        try:
            yaml.safe_dump(document, stream, allow_unicode=True, sort_keys=False)
            stream.flush()
            os.fsync(stream.fileno())
            if path.exists():
                temp.chmod(path.stat().st_mode & 0o777)
            os.replace(temp, path)
        finally:
            temp.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("side", choices=["right", "left"])
    parser.add_argument("--joint", type=int, choices=range(1, 8))
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--left-record", type=Path)
    parser.add_argument("--max-span-mismatch-deg", type=float)
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--interface")
    args = parser.parse_args()
    if not args.check and args.joint is None:
        parser.error("每次采集须指定一个 --joint")
    if not args.check and args.side == "left":
        if args.left_record is None or args.left_record.resolve() == REFERENCE.resolve():
            parser.error("需要独立的 --left-record 文件")
        tol = args.max_span_mismatch_deg
        if tol is None or not math.isfinite(tol) or tol < 0:
            parser.error("需要非负有限 --max-span-mismatch-deg")
    interface = args.interface or ("can0" if args.side == "right" else "can1")
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        bus.bind((interface,))
        for joint in ([args.joint] if args.joint else range(1, 8)):
            encoder = Encoder(bus, joint)
            key = f"J{joint}"
            print(f"{interface} {key} {encoder.stable_angle():.3f}°", flush=True)
            if args.check:
                continue
            path = REFERENCE if args.side == "right" else args.left_record
            with path.with_suffix(path.suffix + ".lock").open("a") as lock:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                reference = yaml.safe_load(REFERENCE.read_text())
                settings = reference["joints"][key]
                if args.side == "right" and settings["stops_deg"] is not None:
                    raise ValueError(f"{key} 已有参考记录")
                if args.side == "left" and settings["stops_deg"] is None:
                    raise ValueError(f"{key} 缺少右臂基准")
                document = reference if args.side == "right" else (
                    yaml.safe_load(path.read_text()) if path.exists() else {})
                if args.side == "left" and key in document:
                    raise ValueError(f"{key} 已有本机测量记录")
                pairs = [capture(encoder, direction, args.gui) for direction in (-1, 1)]
                stops = [round(statistics.mean(pair), 3) for pair in pairs]
                if stops[0] >= stops[1]:
                    raise ValueError("实测挡点顺序错误")
                measurement = dict(time=datetime.now(timezone.utc).isoformat(),
                                   interface=interface, method="witnessed_passive_stops",
                                   repeat_samples_deg=pairs)
                if args.side == "right":
                    settings.update(stops_deg=stops, measurement=measurement)
                else:
                    record = {"left": stops, "right": settings["stops_deg"]}
                    result = compare({key: record}, reference["joints"], tol)[key]
                    document[key] = dict(**record, measurement=measurement, result=result)
                write_yaml(path, document)
                if args.gui:
                    print(f"PROBE_RESULT {path}")
                print(f"已保存 {key} {stops}° → {path}")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, EOFError, KeyboardInterrupt) as exc:
        sys.exit(f"采集已停止：{exc}")
