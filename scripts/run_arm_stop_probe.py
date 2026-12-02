"""Single-axis OpenArm stop survey on SocketCAN. Default is live feedback preview.

Source the ROS environment used to build openarm_gravity_model before running.
--drive requires a mechanically supported arm, an operator observing contact
with both physical stops, and an independently verified drive timeout.
"""
import argparse
from collections import deque
from contextlib import ExitStack
from datetime import datetime, timezone
import fcntl
import math
import os
from pathlib import Path
import select
import signal
import socket
import struct
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from calibrate_joint_zeros import REFERENCE, compare, read_pair
from capture_joint_stops import Encoder, write_yaml
from lib.arm_stop_probe import ARM_HOLD_KD, ARM_HOLD_KP, ARM_TORQUE_LIMITS, ProbeError, arm_approach


ROOT = Path(__file__).resolve().parents[1]
LIMIT = np.array(ARM_TORQUE_LIMITS)
KP = np.array(ARM_HOLD_KP)
KD = np.array(ARM_HOLD_KD)
CRUISE_ACCELERATION = .06
# J2 and J7 triggered protection in fast round-trip simulation.
CRUISE_SPEED_LIMITS = (.165, .055, .195, .165, .065, .12, .065)
HOME_TOLERANCE = math.radians(.2)


class ArmBus:
    def __init__(self, bus, joints=range(1, 8)):
        self.joints = tuple(joints)
        if not self.joints or len(set(self.joints)) != len(self.joints) or any(j not in range(1, 8) for j in self.joints):
            raise ValueError("仅支持 J1–J7 且轴号不可重复")
        self.bus = bus
        self.params = []
        for joint in self.joints:
            encoder = Encoder(bus, joint)
            vmax, tmax = [encoder.parameter(reg, "<f") for reg in (22, 23)]
            mode, timeout = [encoder.parameter(reg, "<I") for reg in (10, 9)]
            if mode != 1 or not all(math.isfinite(v) and v > 0 for v in (vmax, tmax)):
                raise ProbeError(f"J{joint} 的模式或编码量程不符")
            self.params.append((encoder.scale, vmax, tmax, timeout))

    def send(self, can_id, payload):
        self.bus.send(struct.pack("=IB3x8s", can_id, 8, payload))

    def enable(self):
        # Consume each enable acknowledgment before starting feedback polling.
        # Otherwise the first cycles may read the previous command's state.
        self.drive_state(0xfc)
        for _ in range(7):
            if not select.select([self.bus], [], [], .003)[0]:
                break
            self.bus.recv(72)

    def frame(self, torques=None, enabled=False, local_loops=None):
        positions, speeds, measured_torques = [], [], []
        if torques is not None:
            torques = np.asarray(torques)
            budgets = np.minimum([LIMIT[j - 1] for j in self.joints], [p[2] for p in self.params])
            if torques.shape != (len(self.joints),) or not np.isfinite(torques).all() or np.any(abs(torques) > budgets):
                raise ProbeError("本轮关节力矩无效或超限")
        local_loops = local_loops or {}
        for idx, (position, velocity, stiffness, damping) in local_loops.items():
            pmax, vmax, _, _ = self.params[idx]
            if not (abs(position) <= pmax and abs(velocity) <= vmax
                    and 0 <= stiffness <= 500 and 0 <= damping <= 5):
                raise ProbeError("本地位置速度环指令无效或超限")
        start = time.monotonic()
        for idx, (pmax, vmax, tmax, _) in enumerate(self.params):
            joint = self.joints[idx]
            if torques is None:
                self.send(0x7ff, bytes([joint, 0, 0xcc, 0, 0, 0, 0, 0]))
            else:
                tau = torques[idx]
                position, velocity, stiffness, damping = local_loops.get(idx, (0., 0., 0., 0.))
                raw_q = round((position / pmax + 1) * 65535 / 2)
                raw_v = round((velocity / vmax + 1) * 4095 / 2)
                raw_kp = int(stiffness * 4095 / 500)
                raw_kd = int(damping * 4095 / 5)
                raw = int((tau / tmax + 1) * 4095 / 2)
                self.send(joint, bytes([raw_q >> 8, raw_q & 255, raw_v >> 4,
                                        (raw_v & 15) << 4 | raw_kp >> 8, raw_kp & 255,
                                        raw_kd >> 4, (raw_kd & 15) << 4 | raw >> 8, raw & 255]))
            while True:
                remaining = .04 - (time.monotonic() - start)
                if remaining <= 0:
                    raise ProbeError("本轮 CAN 反馈超时")
                self.bus.settimeout(remaining)
                frame = self.bus.recv(72)
                can_id, length = struct.unpack_from("=IB", frame)
                payload = frame[8:16]
                if can_id == 16 + joint and length == 8 and payload[0] & 15 == joint:
                    break
            if payload[0] >> 4 != int(enabled):
                raise ProbeError(f"J{joint} 状态与预期不符，状态字 {payload[0]:#x}")
            positions.append((int.from_bytes(payload[1:3], "big") * 2 / 65535 - 1) * pmax)
            speeds.append(((payload[3] * 16 + (payload[4] >> 4)) * 2 / 4095 - 1) * vmax)
            torque_code = (payload[4] & 15) * 256 + payload[5]
            measured_torques.append((torque_code * 2 / 4095 - 1) * tmax)
        self.measured_torques = measured_torques
        return np.array(positions), np.array(speeds)

    def drive_state(self, code):
        failure = None
        for joint in self.joints:
            try:
                self.send(joint, bytes([255] * 7 + [code]))
            except OSError as exc:
                if code != 0xfd:
                    raise
                failure = exc
        if failure:
            raise failure


def gravity_at(process, side, q, *, drag=False, timeout=.04):
    mode = f"drag-{side}" if drag else side
    process.stdin.write(mode + "," + ",".join(map(str, q)) + "\n")
    process.stdin.flush()
    if not select.select([process.stdout], [], [], timeout)[0]:
        raise ProbeError("重力模型超时")
    values = np.fromstring(process.stdout.readline(), sep=",")
    if len(values) != (8 if drag else 7) or not np.isfinite(values).all():
        raise ProbeError("重力模型返回无效")
    return values


class ProbeSpeed:
    def __init__(self):
        self.history = deque()
        self.fast_since = None

    def update(self, now, position, raw, axis, command_speed=0., cruise_spike=False):
        self.history.append((now, position))
        while len(self.history) > 2 and now - self.history[1][0] >= .06:
            self.history.popleft()
        sample_time, sample_position = self.history[0]
        span = now - sample_time
        speed = (position - sample_position) / span if span >= .05 else 0.
        if abs(raw) >= max(.16, command_speed + .035):
            self.fast_since = now if self.fast_since is None else self.fast_since
        else:
            self.fast_since = None
        peak_limit = max(.48 if cruise_spike else .20, command_speed + .06)
        if (abs(raw) >= peak_limit
                or (self.fast_since is not None and now - self.fast_since >= .025)):
            raise ProbeError(f"J{axis} 瞬时速度异常 {raw:.4f} rad/s，"
                             f"编码器位移测速 {speed:.4f} rad/s，角度 {math.degrees(position):.3f}°")
        return speed


def cruise_target(probe_speed, cruise_speed, distance):
    return min(cruise_speed, math.sqrt(probe_speed ** 2 + 2 * CRUISE_ACCELERATION * distance))


def hold_frame(arm, model, side, q, dq, reference, trim=None):
    gravity = gravity_at(model, side, q)
    if trim is not None:
        gravity = gravity + trim
    damping = KD.copy()
    damping[3] = 5.0
    effort = gravity + KP * (reference - q) - damping * dq
    reserve = KP * .0105 + damping * .06
    if np.any(abs(effort) + reserve > LIMIT):
        raise ProbeError("关节位置保持力矩超过预算")
    loops = {j: (target, 0., KP[j], damping[j]) for j, target in enumerate(reference)}
    return arm.frame(gravity, enabled=True, local_loops=loops)


def move_elbow(arm, model, side, q, dq, reference, goal):
    """Ramp J4's position while holding J1 and the remaining joints."""
    elbow = 3
    fixed = np.arange(7) != elbow
    target = reference.copy()
    speed, acceleration = .015, .05
    velocity, settled = 0., 0.
    previous = time.monotonic() - .01
    deadline = previous + abs(goal - target[elbow]) / speed + 25
    next_report = previous + 20.
    speed_check = ProbeSpeed()
    print(f"J4 预定位 {math.degrees(q[elbow]):.2f}° → {math.degrees(goal):.2f}°", flush=True)
    while True:
        now = time.monotonic()
        dt, previous = now - previous, now
        if not 0 < dt <= .05 or now > deadline:
            raise ProbeError("J4 预定位周期或总时长异常")
        if max(abs(reference[fixed] - q[fixed])) > math.radians(3) or max(abs(dq[fixed])) > .3:
            raise ProbeError("J4 预定位时，其他关节离开保持位")
        actual_speed = speed_check.update(now, q[elbow], dq[elbow], elbow + 1)
        if abs(actual_speed) > .12 or abs(target[elbow] - q[elbow]) > .055:
            raise ProbeError(f"J4 预定位跟踪异常，位置 {math.degrees(q[elbow]):.2f}°"
                             f"，位移测速 {actual_speed:.3f} rad/s")
        error = goal - target[elbow]
        desired = 0. if abs(dq[elbow]) > .075 else np.clip(error / .25, -speed, speed)
        velocity += np.clip(desired - velocity, -acceleration * dt, acceleration * dt)
        target[elbow] += np.clip(velocity * dt, min(0., error), max(0., error))
        q, dq = hold_frame(arm, model, side, q, dq, target)
        if now >= next_report:
            print(f"J4 预定位到 {math.degrees(q[elbow]):.2f}°", flush=True)
            next_report = now + 20.
        if abs(q[elbow] - goal) < math.radians(1.5) and abs(dq[elbow]) < .035 and abs(velocity) < .005:
            settled += dt
            if settled >= .4:
                target[elbow] = goal
                return q, dq, target
        else:
            settled = 0.
        time.sleep(max(0., .01 - (time.monotonic() - now)))


def survey(arm, model, side, axis, limits, drive, fold_deg=None, cruise=False, negative=None,
           slow_sector=None):
    idx = axis - 1
    q, dq = arm.frame()
    initial = q.copy()
    other = np.arange(7) != idx
    tau = gravity_at(model, side, q)
    print("起始角度 (°)", np.round(np.rad2deg(q), 3))
    print("重力模型 (N·m)", np.round(tau, 3))
    print("驱动器 TIMEOUT 原始值", [p[3] for p in arm.params], flush=True)
    if not drive:
        # Evaluate a first approach with actual encoder data; no MIT frames.
        for a in range(7):
            probe = arm_approach(a, q[a], limits[a][0], -1, side)
            probe.step(q[a], dq[a], tau[a], .01)
        return
    if any(p[3] == 0 for p in arm.params):
        raise ProbeError("驱动器 TIMEOUT 为 0，未建立掉线停机保障")
    start_limit = math.radians(30 if axis in (4, 7) else 15)
    if max(abs(dq)) > .05 or abs(q[idx]) > start_limit:
        raise ProbeError("起始姿态未停稳或距零位过远")
    if input("确认已支撑、急停可用、CAN 映射及通讯掉线停机已验证，输入接口及轴号：") != f"{side} J{axis}":
        raise ProbeError("取消")
    # Reacquire state after the operator prompt.
    q, dq = arm.frame()
    if max(abs(q - initial)) > .01 or max(abs(dq)) > .05:
        raise ProbeError("确认期间姿态发生变化")
    results = []
    target, trim = q[idx], 0.
    home = 0. if side == "right" else initial[idx]
    trace = deque(maxlen=16)
    speed_check = ProbeSpeed()
    try:
        arm.enable()
        q, dq = arm.frame(enabled=True)
        original = initial.copy()
        if fold_deg is not None:
            q, dq, initial = move_elbow(arm, model, side, q, dq, initial, math.radians(fold_deg))
            target = q[idx]
        previous = time.monotonic() - .01
        for direction, expected in zip((-1, 1), limits[idx]):
            resumed = direction < 0 and negative is not None
            samples = [math.radians(value) for value in negative] if resumed else []
            phases = ("home",) if resumed else ("contact", "retreat", "repeat", "home")
            for phase in phases:
                goal = expected
                sign = direction
                if phase == "retreat":
                    sign = -direction
                    goal = samples[0] + sign * math.radians(3 if axis == 1 else 6)
                elif phase == "home":
                    goal = home
                    sign = 1 if goal > q[idx] else -1
                control = arm_approach(idx, q[idx], goal, sign, side,
                                       retreat=phase in ("retreat", "home"),
                                       pull=idx == 0 and phase == "retreat")
                control.target, control.gravity_trim = target, trim
                if phase == "home":
                    control.position_kp, control.position_kd = KP[idx], max(KD[idx], 2.0)
                if cruise and side == "right" and idx == 0 and phase == "retreat":
                    control.retreat_floor = 1.0
                probe_speed = control.speed
                normal_cruise = .055 if probe_speed < .03 else .065
                cruise_speed = CRUISE_SPEED_LIMITS[idx] if side == "right" else normal_cruise
                fast_profile = cruise and cruise_speed > normal_cruise
                ramped_speed = min(probe_speed, max(.005, sign * dq[idx]))
                slow_zone = control.window if phase in ("contact", "repeat") else math.radians(2)
                settled = 0.
                label = {"contact": "探测", "retreat": "退离", "repeat": "复测", "home": "回零"}[phase]
                print(f"J{axis} {'正' if direction > 0 else '负'}端 {label}，"
                      f"当前 {math.degrees(q[idx]):.3f}°", flush=True)
                next_report = time.monotonic() + 30.
                while True:
                    now = time.monotonic()
                    dt, previous = now - previous, now
                    gravity = gravity_at(model, side, q)
                    drift = initial - q
                    hold_fault = other & ((abs(dq) > .3) | (abs(drift) > math.radians(3)))
                    if np.any(hold_fault):
                        j = int(np.flatnonzero(hold_fault)[0])
                        raise ProbeError(f"J{j + 1} 离开保持位，偏差 {math.degrees(drift[j]):+.3f}°，"
                                         f"速度 {dq[j]:+.3f} rad/s")
                    command = gravity + KP * (initial - q) - KD * dq
                    if cruise:
                        # Rate-limit the velocity reference on phase changes,
                        # and slow before the whole possible contact region.
                        brake_margin = math.radians(3) if phase in ("contact", "repeat") else 0.
                        remaining = max(0., sign * (goal - q[idx]) - slow_zone - brake_margin)
                        requested_speed = min(normal_cruise, probe_speed + remaining * .10)
                        if fast_profile and phase in ("contact", "home"):
                            # Rejoin the validated low-speed trajectory well
                            # before the stop, particularly after descending.
                            braking_distance = max(0., remaining - math.radians(28))
                            if braking_distance:
                                requested_speed = cruise_target(normal_cruise, cruise_speed, braking_distance)
                        if slow_sector is not None:
                            low, high = slow_sector
                            sector_distance = max(0., low - q[idx], q[idx] - high)
                            requested_speed = cruise_target(probe_speed, requested_speed, sector_distance)
                        delta_speed = CRUISE_ACCELERATION * dt
                        ramped_speed += np.clip(requested_speed - ramped_speed, -delta_speed, delta_speed)
                        control.speed = ramped_speed
                        # Only widen tracking headroom for commanded cruise.
                        # As we slow down, restore the original probe threshold.
                        if fast_profile:
                            control.speed_limit = max(.12, ramped_speed + .055)
                    trace.append((phase, round(math.degrees(q[idx]), 3),
                                  round(float(dq[idx]), 4), round(float(gravity[idx]), 3)))
                    speed = dq[idx]
                    if idx == 0 or fast_profile:
                        # Allow a single larger drive-speed sample on J1's
                        # fast segment; the sustained and encoder guards still run.
                        cruise_spike = (idx == 0 and fast_profile and phase in ("contact", "home")
                                        and not control.torque_probe
                                        and min(requested_speed, ramped_speed) > .07)
                        speed = speed_check.update(now, q[idx], dq[idx], axis,
                                                   ramped_speed if fast_profile else 0., cruise_spike)
                    if (phase in ("contact", "repeat") and not control.torque_probe
                            and abs(q[idx] - goal) <= control.window + math.radians(1)
                            and abs(speed) <= .045):
                        control.torque_probe = True
                        control.positions.clear()
                        print(f"J{axis} 接近挡点，切换到限幅力矩探测", flush=True)
                    try:
                        selected, contact = control.step(q[idx], speed, gravity[idx], dt)
                    except ProbeError as exc:
                        raise ProbeError(
                            f"{exc}；J{axis} {label}，目标速度 {sign * control.speed:+.3f}，"
                            f"反馈速度 {speed:+.3f} rad/s，实测力矩 "
                            f"{arm.measured_torques[idx]:+.3f}，模型重力 {gravity[idx]:+.3f}，"
                            f"摩擦辅助 {sign * control.breakaway:+.3f} N·m"
                        ) from exc
                    if idx == 0 or phase == "home":
                        # Shift part of the damping to the drive so it can react
                        # between host frames as the joint breaks static friction.
                        damping = 5.
                        stiffness = 16.
                        position = control.target
                        velocity = sign * control.speed
                        split_speed = speed
                        if phase == "home":
                            stiffness, damping = control.position_kp, control.position_kd
                            velocity = 0.
                            split_speed = dq[idx]
                        elif control.torque_probe:
                            stiffness = 0.
                            velocity = sign * min(control.speed, .015)
                        # Use the same speed as the outer controller when
                        # splitting its torque. Raw velocity here would feed
                        # high-frequency drive feedback back into feedforward.
                        command[idx] = selected - damping * (velocity - split_speed) - stiffness * (position - q[idx])
                        local_reserve = damping * .05 + stiffness * (.003 + control.speed_limit * .025)
                        if abs(selected) + local_reserve > LIMIT[idx]:
                            raise ProbeError(f"J{axis} 本地闭环超过力矩预算")
                        # Drive-side holding is the same structure as the
                        # console's whole-arm jog, with a per-frame torque check.
                        local_loops = {
                            j: (initial[j], 0., KP[j], KD[j]) for j in np.flatnonzero(other)
                        }
                        local_loops[idx] = (position, velocity, stiffness, damping)
                        hold_budget = abs(command) + KP * (.003 + .30 * .025) + KD * .06
                        if np.any(hold_budget[other] > LIMIT[other]):
                            raise ProbeError("保持轴的位置速度环超过力矩预算")
                        command[other] = gravity[other]
                        q, dq = arm.frame(command, enabled=True, local_loops=local_loops)
                    else:
                        command[idx] = selected
                        q, dq = arm.frame(command, enabled=True)
                    time.sleep(max(0., .01 - (time.monotonic() - now)))
                    if now >= next_report:
                        print(f"J{axis} {label} {math.degrees(q[idx]):.3f}°"
                              f"，速度 {speed:.3f} rad/s，前馈 {command[idx]:.3f} N·m"
                              f"，起步补偿 {control.breakaway:.3f} N·m", flush=True)
                        next_report = now + 30.
                    if phase in ("contact", "repeat") and contact is not None:
                        measured_torque = arm.measured_torques[idx]
                        residual = sign * (measured_torque - gravity[idx] - control.gravity_trim)
                        if residual < .25:
                            raise ProbeError(f"J{axis} 停转，但实测负载增量仅 {residual:.3f} N·m")
                        print(f"J{axis} 候选挡点 {math.degrees(contact):.3f}°"
                              f"，实测力矩 {measured_torque:.3f} N·m", flush=True)
                        samples.append(contact)
                        break
                    if phase == "retreat" and sign * (q[idx] - goal) >= 0:
                        break
                    if phase == "home":
                        if abs(q[idx] - goal) < HOME_TOLERANCE and abs(dq[idx]) < .025:
                            settled += dt
                            if settled >= .4:
                                break
                        else:
                            settled = 0.
                    if contact is not None:
                        raise ProbeError(f"{phase} 阶段提前受阻")
                target, trim = control.target, control.gravity_trim
            if abs(samples[0] - samples[1]) > math.radians(.5):
                raise ProbeError("同端复测不一致")
            results.append(list(map(float, np.rad2deg(samples))))
        if fold_deg is not None:
            initial[idx] = home
            q, dq, _ = move_elbow(arm, model, side, q, dq, initial, original[3])
            if abs(q[idx] - home) >= HOME_TOLERANCE:
                raise ProbeError(f"展开结束后 J1 未保持零位，读数 {math.degrees(q[idx]):.3f}°")
    except ProbeError:
        print("末段反馈 (阶段, 角度°, 速度rad/s, 重力矩N·m)", list(trace), flush=True)
        raise
    finally:
        arm.drive_state(0xfd)
    return results


def read_repeated_negative(path, side, axis, interface, lower):
    record = yaml.safe_load(path.read_text())
    if not isinstance(record, dict) or (
        record.get("side"), record.get("joint"), record.get("interface"), record.get("status")
    ) != (side, axis, interface, "negative_repeated"):
        raise ProbeError("负端复测记录与目标轴不符")
    angles = record.get("repeat_samples_deg", [])
    if (not isinstance(angles, list) or len(angles) != 2
            or any(type(a) not in (float, int) or not math.isfinite(a) for a in angles)
            or any(abs(math.radians(a) - lower) > math.radians(5) for a in angles)
            or abs(angles[0] - angles[1]) > .5):
        raise ProbeError("负端复测数据超出允许范围")
    return angles


def left_zero_preview(axis, stops, reference_joint):
    key = f"J{axis}"
    baseline = reference_joint["stops_deg"]
    tolerance = .5
    result = compare({key: {"left": stops}}, {key: reference_joint}, tolerance)[key]
    return dict(right_reference_deg=baseline, span_tolerance_deg=tolerance, **result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("side", choices=("left", "right"))
    parser.add_argument("--axis", required=True, type=int, choices=range(1, 8))
    parser.add_argument("--drive", action="store_true")
    parser.add_argument("--fold-deg", type=float, choices=(45., 90., 135.),
                        help="position J4 before surveying right J1, then restore J4")
    parser.add_argument("--cruise", action="store_true",
                        help="increase speed away from the limit or return target")
    parser.add_argument("--slow-sector-deg", nargs=2, type=float, metavar=("LOW", "HIGH"),
                        help="keep probe speed through a fixture-specific sector")
    parser.add_argument("--resume-negative", type=Path,
                        help="resume at negative-end return-to-zero from two recorded approaches")
    parser.add_argument("--candidate-only", action="store_true",
                        help="save the measurements without opening the reference confirmation prompt")
    args = parser.parse_args()
    slow_sector = args.slow_sector_deg
    if slow_sector is not None:
        if not args.cruise or not all(map(math.isfinite, slow_sector)) or slow_sector[0] >= slow_sector[1]:
            parser.error("--slow-sector-deg requires --cruise and increasing finite angles")
        slow_sector = tuple(map(math.radians, slow_sector))
    if args.fold_deg is not None and (args.side != "right" or args.axis != 1):
        parser.error("--fold-deg is for right J1")
    side = args.side
    iface = os.environ.get(f"OPENARM_{side.upper()}_FOLLOWER_CAN", "can0" if side == "right" else "can1")
    urdf = Path(os.environ.get("OPENARM_URDF", ROOT / "assets/v1.urdf"))
    gravity_yaml = Path(os.environ.get("OPENARM_GRAVITY_YAML", ROOT / "config/gravity_comp.yaml"))
    tree = ET.parse(urdf)
    limits = []
    for axis in range(1, 8):
        limit = tree.find(f".//joint[@name='openarm_{side}_joint{axis}']/limit")
        limits.append([float(limit.get(k)) for k in ("lower", "upper")])
    key = f"J{args.axis}"
    reference_joint = None
    if side == "left":
        reference_joint = yaml.safe_load(REFERENCE.read_text())["joints"][key]
        if reference_joint["stops_deg"] is not None:
            right_stops = read_pair(reference_joint["stops_deg"])
            limits[args.axis - 1] = sorted(
                math.radians(stop * reference_joint["mirror_sign"]) for stop in right_stops)
    negative = None if args.resume_negative is None else read_repeated_negative(
        args.resume_negative, side, args.axis, iface, limits[args.axis - 1][0])
    with ExitStack() as stack:
        bus = stack.enter_context(socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW))
        bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        bus.bind((iface,))
        arm = ArmBus(bus)
        evaluator = stack.enter_context(subprocess.Popen(
            [ROOT / "build/openarm_gravity_model", urdf, gravity_yaml],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True))
        stack.callback(evaluator.stdin.close)
        samples = survey(arm, evaluator, side, args.axis, limits, args.drive,
                         args.fold_deg, args.cruise, negative, slow_sector)
        if samples:
            arm.frame()  # Verify all drives are disabled before accepting the result.
            stamp = datetime.now(timezone.utc)
            path = ROOT / "recordings/joint_stops" / f"{side}-J{args.axis}-{stamp.strftime('%Y%m%dT%H%M%S%fZ')}.yaml"
            path.parent.mkdir(parents=True, exist_ok=True)
            stops = np.mean(samples, axis=1).tolist()
            record = dict(side=side, joint=args.axis, interface=iface,
                          timestamp=stamp.isoformat(), status="candidate",
                          elbow_fold_deg=args.fold_deg, slow_sector_deg=args.slow_sector_deg,
                          resumed_negative=str(args.resume_negative) if negative is not None else None,
                          repeat_samples_deg=samples, stops_deg=stops)
            if reference_joint is not None:
                preview = left_zero_preview(args.axis, stops, reference_joint)
                record["left_zero_preview"] = preview
            write_yaml(path, record)
            print(f"候选挡点已保存 {path}")
            print(f"PROBE_RESULT {path}", flush=True)
            if reference_joint is not None:
                if preview["status"] == "candidate":
                    print(f"PROBE_LEFT_ZERO 左 {key} 零位修正 {preview['left_zero_at_deg']:+.3f}°"
                          f"，两端推算差 {preview['span_mismatch_deg']:.3f}°", flush=True)
                elif preview["status"] == "span_mismatch":
                    print(f"PROBE_LEFT_ZERO 左右行程相差 {preview['span_mismatch_deg']:.3f}°"
                          f"，超出 {preview['span_tolerance_deg']:.1f}° 容差", flush=True)
                else:
                    print(f"PROBE_LEFT_ZERO 缺少右 {key} 挡点基准", flush=True)
            if side == "right" and not args.candidate_only:
                with REFERENCE.with_suffix(".yaml.lock").open("a") as lock:
                    fcntl.flock(lock, fcntl.LOCK_EX)
                    reference = yaml.safe_load(REFERENCE.read_text())
                    row = reference["joints"][key]
                    if row["stops_deg"] is not None:
                        print(f"{key} 已有参考值，保留本次候选供复核")
                    else:
                        print(f"PROBE_REVIEW {key}", flush=True)
                        if input(f"若现场观察到两端均接触机械挡块，输入 CONFIRM {key}：") == f"CONFIRM {key}":
                            row.update(stops_deg=np.mean(samples, axis=1).tolist(),
                                       measurement={"method": "witnessed_active_stops",
                                                    "timestamp": stamp.isoformat(),
                                                    "elbow_fold_deg": args.fold_deg,
                                                    "repeat_samples_deg": samples})
                            write_yaml(REFERENCE, reference)
                            print(f"PROBE_REFERENCE {key}", flush=True)
                            print(f"已保存 {key} 右臂参考值")


def interrupt_probe(signum, frame):
    raise KeyboardInterrupt


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, interrupt_probe)
    signal.signal(signal.SIGHUP, interrupt_probe)
    try:
        main()
    except (ProbeError, OSError, ValueError, EOFError, KeyboardInterrupt) as exc:
        sys.exit(f"探测结束：{exc}")
