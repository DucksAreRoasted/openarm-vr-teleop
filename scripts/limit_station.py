"""Dedicated seven-joint calibration worker. One process owns one CAN interface."""
import argparse
from collections import deque
from contextlib import ExitStack
import math
import os
import select
import socket
import struct
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np

from openarm_v1_zero import CALIBRATION_SPEED_LIMIT, calibrate_v1
from capture_joint_stops import Encoder
from run_arm_stop_probe import ArmBus, ROOT, gravity_at, hold_frame


def report(positions):
    print("ANGLES", *(f"{v:.4f}" for v in positions), flush=True)


def check_cancel():
    if select.select([sys.stdin], [], [], 0)[0]:
        raise InterruptedError("回零已取消")


def home(arm, model, side, cancel=check_cancel):
    q, dq = arm.frame(enabled=True)
    if max(abs(dq)) > .05:
        raise ValueError("该臂尚未停稳")
    if any(p[3] == 0 for p in arm.params):
        raise ValueError("该臂驱动器 TIMEOUT 为 0，请先配置通信掉线停机")
    cancel()
    tree = ET.parse(os.getenv("OPENARM_URDF", ROOT / "assets/v1.urdf"))
    clearance = np.empty(7)
    step = math.radians(5.)
    for j, angle in enumerate(q):
        joint = tree.find(f".//joint[@name='openarm_{side}_joint{j + 1}']/limit")
        if joint is None:
            raise ValueError(f"缺少 J{j + 1} 限位")
        lower, upper = float(joint.attrib["lower"]), float(joint.attrib["upper"])
        # Choose the side with more travel, keeping the waypoint distinct
        # from both the starting angle and zero (including at elbow extension).
        directions = (1, -1) if side == "right" or j == 3 else (-1, 1)
        candidates = [angle + sign * step for sign in directions]
        valid = [x for x in candidates if lower < x < upper and abs(x) >= step / 2]
        if not valid:
            raise ValueError(f"J{j + 1} 缺少可用的 5° 退让行程")
        clearance[j] = max(valid, key=lambda x: min(x - lower, upper - x))
    for label, goal, tolerance in (("移开", clearance, 1.), ("回零", np.zeros(7), .3)):
        print(f"{side} 七轴{label}中", flush=True)
        q, dq = move_home_segment(arm, model, side, q, dq, goal, label, cancel,
                                  tolerance_deg=tolerance)


def move_home_segment(arm, model, side, q, dq, goal, label, cancel, tolerance_deg=.3,
                      *, feedback_speed_limit=CALIBRATION_SPEED_LIMIT, hold=hold_frame, precision_trim=False):
    start = q.copy()
    tolerances = np.broadcast_to(tolerance_deg, (7,))
    delta = goal - start
    duration = max(1., 1.5 * max(abs(delta)) / .08)
    begin = last = time.monotonic()
    settled = 0.
    next_report = begin
    next_progress = begin + 5.
    recent = deque()
    trim = np.zeros(7)
    trim_cap = np.array([1.2, 1.2, .6, 1.2, .6, .6, .6]) if precision_trim else .6
    while True:
        cancel()
        now = time.monotonic()
        dt, last = now - last, now
        t = min(1., (now - begin) / duration)
        target = start + delta * t * t * (3. - 2. * t)
        error = np.abs(q - target)
        fast_joints = (np.flatnonzero(abs(dq) > feedback_speed_limit)
                       if feedback_speed_limit is not None else ())
        if dt > .05 or max(error) > .06 or len(fast_joints):
            issues = []
            if dt > .05:
                issues.append(f"控制周期 {dt * 1000:.1f} ms > 50 ms")
            for j in np.flatnonzero(error > .06):
                issues.append(f"J{j + 1} 位置误差 {math.degrees(error[j]):.2f}° > 3.44°"
                              f"（目标 {math.degrees(target[j]):+.2f}°，实测 {math.degrees(q[j]):+.2f}°）")
            for j in fast_joints:
                issues.append(f"J{j + 1} 反馈速度 {dq[j]:+.3f} rad/s，限值 ±{feedback_speed_limit:.3f} rad/s")
            raise ValueError(f"{side} {label}跟踪超差：" + "；".join(issues))
        if t == 1.:
            trim = np.clip(trim + 20. * (goal - q) * dt, -trim_cap, trim_cap)
        q, dq = hold(arm, model, side, q, dq, target, trim)
        if now >= next_report:
            report(np.rad2deg(q))
            next_report = now + .1
        position_errors = np.abs(np.rad2deg(q - goal))
        if now >= next_progress:
            j = int(np.argmax(position_errors))
            print(f"{side} {label} 已用 {now-begin:.0f} s，距终点最远 J{j+1}："
                  f"当前 {math.degrees(q[j]):+.2f}°，终点 {math.degrees(goal[j]):+.2f}°", flush=True)
            next_progress = now + 5.
        speeds = np.abs(dq)
        recent.append((now, position_errors, speeds, q.copy()))
        while len(recent) > 1 and recent[1][0] <= now - .4:
            recent.popleft()
        at_goal = t == 1 and np.all(position_errors < tolerances) and max(speeds) < .035
        settled = settled + dt if at_goal else 0.
        # Near zero some stationary wrist drives toggle between adjacent
        # velocity codes. Verify a full window of encoder positions directly.
        encoder_settled = False
        if precision_trim and now - begin >= duration + .4 and now - recent[0][0] >= .4:
            encoder_settled = (np.all(np.max([r[1] for r in recent], axis=0) < tolerances)
                               and np.max([r[2] for r in recent]) < .05
                               and np.max(np.ptp([r[3] for r in recent], axis=0)) < math.radians(.08))
        if settled >= .4 or encoder_settled:
            break
        if now - begin > duration + (30 if precision_trim else 10):
            peak_error = np.max([row[1] for row in recent], axis=0)
            peak_speed = np.max([row[2] for row in recent], axis=0)
            details = [f"J{j+1} 目标 {math.degrees(goal[j]):+.2f}°、当前 {math.degrees(q[j]):+.2f}°、"
                       f"峰值误差 {peak_error[j]:.2f}°（容差 {tolerances[j]:g}°）、峰值速度 {peak_speed[j]:.3f} rad/s、微调力矩 {trim[j]:+.2f} N·m"
                       for j in range(7) if peak_error[j] >= tolerances[j] or peak_speed[j] >= .035]
            raise ValueError(f"{side} {label}未收敛：需连续 0.4 s 各轴误差在容差内、"
                             f"速度 < 0.035 rad/s，已连续满足 {settled:.2f} s。"
                             + "；".join(details))
        time.sleep(max(0., .01 - (time.monotonic() - now)))
    report(np.rad2deg(q))
    return q, dq


def write_zero(bus, encoder, target):
    if not math.isfinite(target) or abs(encoder.stable_angle() - target) > .15:
        raise ValueError("写入前位置偏离计算零位超过 0.15°")
    try:
        bus.send(struct.pack("=IB3x8s", encoder.joint, 8, bytes([255] * 7 + [0xfe])))
        time.sleep(.2)
        if abs(encoder.stable_angle()) > .15:
            raise ValueError("回读角度偏离零位")
    except (ValueError, OSError) as exc:
        raise ValueError(f"写零结果未确认：{exc}") from exc


def write_all_zeros(bus, targets, cancel=check_cancel, side="left"):
    name = "左" if side == "left" else "右"
    if len(targets) != 7 or not all(map(math.isfinite, targets)):
        raise ValueError("需要七个有效的计算零位")
    encoders = [Encoder(bus, j) for j in range(1, 8)]
    for encoder, target in zip(encoders, targets):
        cancel()
        if abs(encoder.stable_angle() - target) > .15:
            raise ValueError(f"{name} J{encoder.joint} 失能后偏离目标，七轴均未写入")
    verified = []
    for encoder, target in zip(encoders, targets):
        try:
            cancel()
            write_zero(bus, encoder, target)
        except (ValueError, OSError) as exc:
            raise ValueError(f"{name} J{encoder.joint} 中止：{exc}。已回读通过："
                             f"{'、'.join(verified) or '无'}；后续轴未写入") from exc
        verified.append(f"J{encoder.joint}")
        print("ZEROED", encoder.joint, flush=True)


def restore_timeouts(bus, arm):
    """Initialize missing volatile watchdogs while all seven drives are disabled."""
    for idx, (scale, vmax, tmax, timeout) in enumerate(arm.params):
        if timeout:
            continue
        joint = idx + 1
        encoder = Encoder(bus, joint)
        encoder.angle()  # Reject a fault or an already enabled drive.
        ticks = 2000  # Damiao TIMEOUT units are 50 microseconds.
        payload = struct.pack("<BBBBI", joint, 0, 0x55, 9, ticks)
        arm.send(0x7ff, payload)
        actual = encoder.parameter(9, "<I")
        if actual != ticks:
            raise ValueError(f"J{joint} TIMEOUT 设置失败，期望 {ticks}，回读 {actual}")
        arm.params[idx] = (scale, vmax, tmax, actual)
        print(f"J{joint} TIMEOUT 已恢复并回读 100 ms", flush=True)


def calibrate(bus, arm, model, side, action, stops):
    q, _ = arm.frame()
    gravity_at(model, side, q, timeout=2.)
    check_cancel()
    restore_timeouts(bus, arm)
    check_cancel()
    try:
        arm.enable()
        if action == "home":
            home(arm, model, side)
        elif action == "left":
            offsets = calibrate_v1(arm, model, side, stops[4], move_home_segment,
                                   check_cancel, report, left_stops=stops)
            print("MIRROR_PREVIEW", *(f"{x:+.4f}" for x in offsets), flush=True)
        else:
            targets = calibrate_v1(arm, model, side, stops[0], move_home_segment,
                                   check_cancel, report)
            check_cancel()
            arm.drive_state(0xfd)
            arm.frame()
            write_all_zeros(bus, targets, side=side)
    finally:
        arm.drive_state(0xfd)


def run(side, iface, action, stops):
    with ExitStack() as stack:
        bus = stack.enter_context(socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW))
        bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        bus.bind((iface,))
        model = stack.enter_context(subprocess.Popen(
            [ROOT / "build/openarm_gravity_model", os.getenv("OPENARM_URDF", ROOT / "assets/v1.urdf"),
             os.getenv("OPENARM_GRAVITY_YAML", ROOT / "config/gravity_comp.yaml")],
            text=True, stdin=subprocess.PIPE, stdout=subprocess.PIPE))
        stack.callback(model.stdin.close)
        calibrate(bus, ArmBus(bus), model, side, action, stops)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=("right", "left", "home"))
    parser.add_argument("interface")
    parser.add_argument("parameters", nargs="*")
    args = parser.parse_args()
    try:
        if args.action == "home":
            if len(args.parameters) != 1 or args.parameters[0] == args.interface:
                parser.error("双臂回零需要不同的右、左 CAN 接口")
            for side, iface in zip(("right", "left"), (args.interface, args.parameters[0])):
                check_cancel()
                run(side, iface, "home", [])
        else:
            stops = list(map(float, args.parameters))
            if len(stops) != (7 if args.action == "left" else 1) or not all(0 < x < 360 for x in stops):
                parser.error("探挡参数无效")
            run(args.action, args.interface, args.action, stops)
    except InterruptedError:
        sys.exit("标定操作已取消")
    except (RuntimeError, ValueError, OSError) as error:
        sys.exit(f"[ERROR] {error}")
