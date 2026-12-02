#!/usr/bin/env python3
"""Build and run the standalone teaching replayer; simulation is the default."""
from __future__ import annotations

import argparse
import csv
import math
import os
import signal
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
LEGACY_SCENE = Path("/home/ducks/motion-trajectory-studio/model_library/OpenArm_V1/scene_table.xml")
REPO_SCENE = ROOT / "models" / "OpenArm_V1" / "scene_table.xml"


def resolve_scene_xml() -> str:
    """Match run.sh: env, then the historical file, then the scene in this repo."""
    override = os.environ.get("OPENARM_MUJOCO_XML", "")
    if override:
        return override
    if LEGACY_SCENE.is_file():
        return str(LEGACY_SCENE)
    return str(REPO_SCENE)


def with_ros_environment(command: list[str]) -> list[str]:
    # A GUI launch may not inherit ROS's Python module paths from a terminal.
    setup = Path("/opt/ros/humble/setup.bash")
    if setup.is_file():
        return ["bash", "-c", '. "$1"; shift; exec "$@"', "replay", str(setup), *command]
    return command


def build(command: list[str]) -> None:
    subprocess.run(with_ros_environment(command), check=True)


def validate_split(path: Path) -> None:
    """Do not let the legacy merger silently drop malformed demonstration rows."""
    with path.open(newline="") as handle:
        reader = csv.DictReader(handle)
        required = {"time"} | {f"q{i}" for i in range(8)} | {f"dq{i}" for i in range(8)}
        if not required.issubset(reader.fieldnames or []):
            raise ValueError(f"{path}: 分臂文件缺少 time/q/dq 列")
        previous = None
        count = 0
        for row in reader:
            try:
                if None in row or any(value is None for value in row.values()):
                    raise ValueError("列数错误")
                values = [float(value) for value in row.values()]
                instant = float(row["time"])
                if not all(math.isfinite(value) for value in values) or instant < 0:
                    raise ValueError("非有限数值或负时间")
                if previous is not None and instant <= previous:
                    raise ValueError("时间未严格递增")
                previous = instant
                count += 1
            except (TypeError, ValueError) as error:
                raise ValueError(f"{path}:{reader.line_num}: {error}") from error
        if count < 2:
            raise ValueError(f"{path}: 至少需要两帧")


def resolve_source(path: Path, temporary: Path) -> Path:
    path = path.expanduser().resolve()
    if path.is_file():
        return path
    if path.is_dir():
        merged = path / "real_teleop_dual_merged.csv"
        if merged.is_file():
            return merged
        left = path / "real_teleop_split/left/real_teleop_left.csv"
        right = path / "real_teleop_split/right/real_teleop_right.csv"
        if left.is_file() and right.is_file():
            validate_split(left)
            validate_split(right)
            from merge_dual_real_recordings import merge
            merged = temporary / "replay.csv"
            merge(left, right, merged, None, "min")
            return merged
    raise ValueError("请选择片段目录（如批次/01）或双臂合并 CSV")


def with_measured_grippers(source: Path, episode: Path, temporary: Path) -> Path:
    """VR merged q stores MIT targets, including a backward step at contact."""
    from merge_dual_real_recordings import interpolate

    times, openings = [], []
    with episode.open(newline="") as handle:
        for row in csv.DictReader(handle):
            t = float(row["time"])
            pair = [float(row["l_obs7"]), float(row["r_obs7"])]
            if (not all(math.isfinite(value) for value in (t, *pair))
                    or t < 0 or (times and t <= times[-1])):
                raise ValueError(f"{episode}: 夹爪反馈时间或位置无效")
            times.append(t)
            openings.append(pair)
    if len(times) < 2:
        raise ValueError(f"{episode}: 夹爪反馈不足两帧")
    output = temporary / "measured_grippers.csv"
    with source.open(newline="") as original, output.open("w", newline="") as dest:
        reader = csv.reader(original)
        header = next(reader)
        indices = [header.index("q7"), header.index("q15")]
        writer = csv.writer(dest)
        writer.writerow(header)
        start = None
        elapsed = 0.
        for row in reader:
            if not row:
                continue
            t = float(row[0])
            if start is None:
                start = t
            elapsed = t - start
            for index, value in zip(indices, interpolate(times, openings, elapsed)):
                row[index] = str(value)
            writer.writerow(row)
    # Both streams start with the same segment. Allow startup and endpoint
    # skew of a few observation frames, but reject an unrelated time span.
    if times[0] > .15 or abs(times[-1] - elapsed) > .15:
        raise ValueError(f"{episode}: 夹爪反馈与动作时间范围不匹配")
    print("[replay] 夹爪开合事件依据同片段编码器反馈", flush=True)
    return output


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--sim", action="store_true")
    mode.add_argument("--real", action="store_true")
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--repeat", type=int, default=1, help="播放次数；0 表示持续循环，直到停止")
    parser.add_argument("--left-can", default="can1")
    parser.add_argument("--right-can", default="can0")
    parser.add_argument("--source-meters", action="store_true")
    parser.add_argument("--check", action="store_true", help="只检查文件与限位，不使能电机")
    parser.add_argument("--wait-for-start", action="store_true", help="到达首帧后保持，等待 play 指令再回放")
    parser.add_argument("--startup-file", type=Path,
                        help="起手轨迹 CSV（夹爪电机弧度），默认沿用 Quest 起手轨迹")
    parser.add_argument("--gripper-events", action="store_true", help=argparse.SUPPRESS)
    for side in ("left", "right"):
        parser.add_argument(f"--{side}-initial", choices=("auto", "open", "grip"), default="auto")
    args = parser.parse_args()
    if not .1 <= args.speed <= 1:
        parser.error("speed 必须在 0.1～1.0 之间")
    if args.repeat < 0:
        parser.error("repeat 必须为非负整数")
    # A private session lets the GUI stop compilation and the servo as one group.
    if os.getpgrp() != os.getpid():
        os.setsid()
    try:
        with tempfile.TemporaryDirectory(prefix="openarm-replay-") as directory:
            source = resolve_source(args.source, Path(directory))
            selected = args.source.expanduser().resolve()
            segment = selected if selected.is_dir() else selected.parent
            episode = segment / "lerobot_episode.csv"
            recorded_timing = (not args.source_meters and episode.is_file()
                    and (selected.is_dir() or selected.name == "real_teleop_dual_merged.csv"))
            if recorded_timing:
                source = with_measured_grippers(source, episode, Path(directory))
            print("[replay] BUILDING", flush=True)
            build(["cmake", "-S", str(ROOT), "-B", str(ROOT / "build"),
                   f"-DPython3_EXECUTABLE={sys.executable}"])
            build(["cmake", "--build", str(ROOT / "build"), "--target",
                   "openarm_teaching_replay", "-j2"])
            command = [str(ROOT / "build/openarm_teaching_replay"), "--csv", str(source),
                       "--real" if args.real else "--sim", "--speed", str(args.speed),
                       "--repeat", str(args.repeat),
                       "--urdf", os.environ.get("OPENARM_TELEOP_URDF", str(ROOT / "assets/v1.urdf")),
                       "--xml", resolve_scene_xml(),
                       "--gravity-yaml", os.environ.get("OPENARM_GRAVITY_YAML", str(ROOT / "config/gravity_comp.yaml")),
                       "--left-can", args.left_can, "--right-can", args.right_can]
            command.extend(["--left-initial", args.left_initial, "--right-initial", args.right_initial])
            if recorded_timing:
                command.append("--recorded-timing")
            if args.source_meters:
                command.append("--source-meters")
            if args.check:
                command.append("--check")
            if args.wait_for_start:
                command.append("--wait-for-start")
            if args.startup_file is not None or args.wait_for_start:
                startup = args.startup_file or Path(os.environ.get(
                    "OPENARM_QUEST_STARTUP_FILE") or ROOT / "assets/steady_action_on_table.csv")
                command.extend(["--startup-file", str(startup.expanduser().resolve())])
            # Keep the wrapper alive to clean temporary merged files after playback.
            child = None
            pending_signals = []
            def forward(sig, _frame):
                if child is None:
                    pending_signals.append(sig)
                elif child.poll() is None:
                    try:
                        child.send_signal(sig)
                    except ProcessLookupError:
                        pass
            signal.signal(signal.SIGINT, forward)
            signal.signal(signal.SIGTERM, forward)
            child = subprocess.Popen(with_ros_environment(command), cwd=ROOT)
            for sig in pending_signals:
                forward(sig, None)
            # Do not report completion to Qt until the servo has disabled motors.
            return child.wait()
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        print(f"[replay][ERROR] {error}", file=sys.stderr, flush=True)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
