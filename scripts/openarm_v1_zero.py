"""OpenArm V1 seven-axis adaptation of Enactic's calibration sequence.

Derived from enactic/openarm_can, setup/openarm-can-zero-position-calibration.
Copyright 2025 Enactic, Inc. Licensed under Apache-2.0 (see
third_party/openarm_can/LICENSE.txt).
"""
from collections import deque
import math
import time

import numpy as np

from calibrate_joint_zeros import LEFT_J4_POSITIVE_STOP_DEG
from run_arm_stop_probe import KD, KP, LIMIT, gravity_at


CALIBRATION_SPEED_LIMIT = .4  # rad/s, measured joint speed


def check_probe_motion(axis, speed, requested, budget, last_limited):
    # The stop search advances at 0.08 rad/s. Abort instead of driving a
    # fast wrist or applying opposite saturated commands on successive frames.
    if abs(speed) > CALIBRATION_SPEED_LIMIT:
        raise ValueError(f"J{axis} 探挡速度异常 {speed:+.3f} rad/s（上限 {CALIBRATION_SPEED_LIMIT:.2f} rad/s）")
    limited = int(np.sign(requested)) if abs(requested) >= budget else 0
    if limited and limited == -last_limited:
        raise ValueError(f"J{axis} 探挡力矩反向限幅，请求 {requested:+.2f} N·m，预算 ±{budget:.2f} N·m")
    return limited


def drive_probe_command(axis, q, dq, target, gravity, budget, release=False):
    """Keep contact-seeking feedback on the drive; SocketCAN supplies a slow reference."""
    kp, kd = (55., 4.) if axis == 1 else (36., 4.) if axis in (2, 3, 4) else (8., 1.6)
    threshold = 5. if axis == 1 else 2. if axis in (2, 3, 4) else .7
    if axis == 4:
        kd = 2.2
    if not all(math.isfinite(x) for x in (q, dq, target, gravity, budget)) or abs(dq) > CALIBRATION_SPEED_LIMIT:
        raise ValueError(f"J{axis} 探挡反馈异常：速度 {dq:+.3f} rad/s")
    # Reserve damping effort at the trip speed and one feedback interval.
    available = budget - kd * CALIBRATION_SPEED_LIMIT - .05
    lower = max(-.11, (-available - gravity) / kp)
    upper = min(.11, (available - gravity) / kp)
    if lower > 0. or upper * kp < (.25 * threshold if axis in (4, 7) else threshold + .05):
        raise ValueError(f"J{axis} 探挡力矩余量不足：重力 {gravity:+.3f} N·m")
    if release:
        return gravity + .25 * threshold, (q, 0., 0., kd)
    return gravity, (q + float(np.clip(target - q, lower, upper)), 0., kp, kd)


def calibrate_v1(arm, model, side, j5_stop_deg, move, cancel, report, *, measured=None, elbow_preview_only=False, hold_zero=False, left_stops=None):
    """Return verified positioning targets in the pre-calibration coordinates."""
    if side not in ("right", "left") or not 0 < j5_stop_deg < 180:
        raise ValueError("V1 侧别或 J5 正向挡块角度无效")
    if left_stops is not None and (side != "left" or len(left_stops) != 7 or
                                   not all(0 < value < 360 for value in left_stops)):
        raise ValueError("左臂镜像探挡需要七轴正挡块角度")
    elbow_stop = left_stops[3] if left_stops is not None else LEFT_J4_POSITIVE_STOP_DEG
    q, dq = arm.frame(enabled=True)
    missing = [f"J{i}" for i, params in enumerate(arm.params, 1) if not params[3]]
    if missing:
        raise ValueError(f"标零前 TIMEOUT 为 0：{'、'.join(missing)}")
    if max(abs(dq)) > .05:
        joint = int(np.argmax(abs(dq)))
        raise ValueError(f"标零前 J{joint+1} 尚未停稳，实测 {dq[joint]:+.3f} rad/s")
    reference = q.copy()
    zeros = np.full(7, np.nan)
    sign = 1 if side == "right" else -1

    budgets = np.minimum(LIMIT, [p[2] for p in arm.params])
    next_limit_log = 0.

    support_trim = np.zeros(7)
    stiffness = KP.copy()
    damping = KD.copy()
    damping[3] = 5.

    def frame(q, dq, target, trim, gravity, probe_axis=None, probe_effort=0., release=False, direction=1):
        nonlocal next_limit_log
        fastest = int(np.argmax(np.abs(dq)))
        if abs(dq[fastest]) > CALIBRATION_SPEED_LIMIT:
            raise ValueError(f"J{fastest+1} 反馈速度 {dq[fastest]:+.3f} rad/s，限值 ±{CALIBRATION_SPEED_LIMIT:.3f} rad/s")
        overloaded = np.flatnonzero(abs(gravity) > budgets)
        if overloaded.size:
            j = overloaded[0]
            raise ValueError(f"J{j+1} 重力矩 {gravity[j]:+.2f} N·m 超过预算 {budgets[j]:.2f} N·m")
        requested = gravity + trim + stiffness * (target - q) - damping * dq
        if probe_axis is not None:
            requested[probe_axis] = gravity[probe_axis] + probe_effort
        probe_loop = None
        if probe_axis in (0, 1, 3, 4, 5, 6) or (side == "right" and probe_axis == 2):
            j = probe_axis
            ff, (pos, vel, kp, kd) = drive_probe_command(j + 1, direction*q[j], direction*dq[j],
                                                         direction*target[j], direction*gravity[j], budgets[j], release)
            probe_ff, probe_loop = direction*ff, (direction*pos, direction*vel, kp, kd)
            requested[j] = probe_ff + probe_loop[2] * (probe_loop[0] - q[j]) - probe_loop[3] * dq[j]
        limited = np.flatnonzero(abs(requested) > budgets)
        now = time.monotonic()
        if limited.size and now >= next_limit_log:
            detail = "、".join(f"J{j+1} {requested[j]:+.2f} / ±{budgets[j]:.2f} N·m" for j in limited)
            print(f"[WARN] {side} 定位力矩限幅（请求 / 上限）：{detail}", flush=True)
            next_limit_log = now + 2.
        # Keep the motor-side PD loop on axes with headroom. Where that loop
        # cannot guarantee the budget, issue a bounded torque for this frame.
        feedforward = gravity + trim
        reserve = stiffness * .0105 + damping * .06
        local = {}
        command = np.clip(requested, -budgets, budgets)
        for j in range(7):
            if j != probe_axis and abs(requested[j]) + reserve[j] <= budgets[j] and abs(feedforward[j]) <= budgets[j]:
                local[j] = (target[j], 0., stiffness[j], damping[j])
                command[j] = feedforward[j]
        if probe_loop is not None:
            local[probe_axis] = probe_loop
            command[probe_axis] = probe_ff
        return arm.frame(command, enabled=True, local_loops=local)

    def hold(arm, model, side, q, dq, target, trim):
        support_trim[:] = trim
        return frame(q, dq, target, trim, gravity_at(model, side, q))

    def position(axis, radians, *, fold=False):
        nonlocal q, dq
        reference[axis - 1] = radians
        print(f"{side} J{axis} 定位 {math.degrees(q[axis-1]):+.2f}° → {math.degrees(radians):+.2f}°", flush=True)
        tolerances = np.full(7, .8)
        if fold:
            tolerances[3] = 2.
        q, dq = move(arm, model, side, q, dq, reference.copy(), f"J{axis} 定位",
                     cancel, tolerance_deg=tolerances, feedback_speed_limit=CALIBRATION_SPEED_LIMIT, hold=hold,
                     precision_trim=side == "right" and measured is not None)
        if fold:
            reference[3] = q[3]
            print(f"{side} 折肘停稳，保持 J4 {math.degrees(q[3]):+.2f}°", flush=True)

    def probe(axis, stop_deg, direction):
        nonlocal q, dq
        j = axis - 1
        print(f"{side} J{axis} 寻找{'正' if direction > 0 else '负'}向挡块", flush=True)
        began = last = time.monotonic()
        start_angle = q[j]
        reference[j] = start_angle
        support_trim[j] = 0.
        contact = 0.
        contact_angle = start_angle
        last_limited = 0
        # Detect contact from effort above gravity. Reserve torque for holding
        # the arm; in particular the local wrist budget is only 2 N.m.
        threshold = min(5. if axis == 1 else 2., budgets[j] * .35)
        speed_threshold = .0125 if axis == 1 else .1
        next_progress = began + 5.
        next_report = began
        while True:
            cancel()
            now = time.monotonic()
            dt, last = now - last, now
            if dt > .05 or now - began > 100 or abs(q[j] - start_angle) > math.tau:
                raise ValueError(f"J{axis} 探挡超时或超行程")
            gravity = gravity_at(model, side, q)
            drive_controlled = side == "right" or axis in (1, 2, 4, 5, 6, 7)
            speed = .045 * min(1., now - began) if drive_controlled else .08
            reference[j] += direction * speed * dt
            # Limit commanded spring deflection while advancing into a stop.
            reference[j] = q[j] + np.clip(reference[j] - q[j], -.12, .12)
            effort = KP * (reference - q) - KD * dq
            headroom = budgets[j] - direction * gravity[j]
            if np.any(abs(gravity) >= budgets) or headroom <= (.5 if direction == 1 and axis == 4 else threshold):
                raise ValueError(f"J{axis} 重力补偿后剩余力矩不足以确认挡块")
            support_trim[:] = np.clip(support_trim + 20. * (reference - q) * dt, -.6, .6)
            support_trim[j] = 0.
            if not drive_controlled:
                last_limited = check_probe_motion(axis, dq[j], gravity[j] + effort[j], budgets[j], last_limited)
            q, dq = frame(q, dq, reference, support_trim, gravity, j, effort[j], direction=direction)
            if drive_controlled and abs(arm.measured_torques[j]) > budgets[j]:
                raise ValueError(f"J{axis} 实测力矩超过预算：{arm.measured_torques[j]:+.2f} N·m")
            error = abs(q - reference)
            error[j] = 0.
            other = int(np.argmax(error))
            if error[other] > .06:
                raise ValueError(f"J{axis} 探挡时 J{other+1} 偏离：目标 {math.degrees(reference[other]):+.2f}°，"
                                 f"实测 {math.degrees(q[other]):+.2f}°")
            load = direction * (arm.measured_torques[j] - gravity[j])
            if (abs(dq[j]) >= speed_threshold or load <= threshold
                    or abs(q[j] - contact_angle) > math.radians(.06)):
                contact = 0.
                contact_angle = q[j]
            else:
                contact += dt
            if contact >= .16:
                # Unload elastic deflection before recording the contact angle.
                hit = q[j]
                window = deque()
                unload_start = time.monotonic()
                while True:
                    cancel()
                    gravity = gravity_at(model, side, q)
                    release = direction * (.25 * threshold) - KD[j] * dq[j]
                    if not drive_controlled:
                        last_limited = check_probe_motion(axis, dq[j], gravity[j] + release, budgets[j], last_limited)
                    q, dq = frame(q, dq, reference, support_trim, gravity, j, release, release=True, direction=direction)
                    now = time.monotonic()
                    if abs(q[j] - hit) > math.radians(2) or np.any(np.abs(np.delete(q - reference, j)) > .06):
                        raise ValueError(f"J{axis} 探挡卸力后位置不稳定（接触 {math.degrees(hit):.2f}°，当前 {math.degrees(q[j]):.2f}°）")
                    window.append((now, q[j]))
                    while len(window) > 1 and window[1][0] <= now - .25:
                        window.popleft()
                    samples = [x[1] for x in window]
                    span = math.degrees(max(samples) - min(samples))
                    if now-unload_start >= .5 and now-window[0][0] >= .25 and span <= .10 and abs(dq[j]) < .035:
                        break
                    if now-unload_start > 2.:
                        raise ValueError(f"J{axis} 卸力未停稳：近 0.25 s 位移范围 {span:.3f}°，"
                                         f"当前速度 {dq[j]:+.3f} rad/s")
                    time.sleep(.01)
                reference[j] = q[j]
                zeros[j] = q[j] - math.radians(stop_deg)
                print(f"{side} J{axis} 挡块 {math.degrees(q[j]):+.3f}°，"
                      f"计算零位 {math.degrees(zeros[j]):+.3f}°", flush=True)
                return
            if now >= next_progress:
                print(f"{side} J{axis} 探挡已用 {now-began:.0f} s，当前 {math.degrees(q[j]):+.2f}°，"
                      f"扣除重力的探挡力矩 {load:+.2f} N·m", flush=True)
                next_progress = now + 5.
            if now >= next_report:
                report(np.rad2deg(q))
                next_report = now + .1
            time.sleep(max(0., .01 - (time.monotonic() - now)))

    # Upstream right/left sequences, excluding the gripper. J2 clearance
    # and the folded elbow are needed before the shoulder reaches its stop.
    if side == "left" or elbow_preview_only:
        initial_elbow = q[3]
        if elbow_preview_only and hold_zero:
            fixed = np.arange(7) != 3
            if max(abs(q[fixed])) > math.radians(1.):
                raise ValueError("其余六轴有轴距零超过 1°，未开始预览")
            reference[fixed] = 0.
            q, dq = move(arm, model, side, q, dq, reference.copy(), "其余六轴保持零位", cancel,
                         tolerance_deg=.30, feedback_speed_limit=CALIBRATION_SPEED_LIMIT, hold=hold, precision_trim=True)
        # Carry the forearm through horizontal in position control. Switch to
        # the low-force contact search well before the measured flexion stop.
        approach = math.radians(elbow_stop - 20.)
        if left_stops is not None or q[3] < approach:
            position(4, approach, fold=True)
        probe(4, elbow_stop, 1)
        first = q[3]
        # Repeat mirrored measurements from the same approach pose so that
        # friction and support load have a comparable history on both passes.
        retreat = approach if left_stops is not None else first - math.radians(8.)
        position(4, retreat, fold=True)
        if first - q[3] < math.radians(6.):
            raise ValueError(f"{side} J4 未充分离开正挡块")
        probe(4, elbow_stop, 1)
        readings = np.rad2deg([first, q[3]])
        difference = abs(readings[1] - readings[0])
        print(f"{side} J4 正挡块两次读数 {readings[0]:+.4f}°、{readings[1]:+.4f}°，差 {difference:.4f}°", flush=True)
        if difference > .5:
            raise ValueError(f"{side} J4 两次正挡块读数相差超过 0.5°")
        zeros[3] = math.radians(float(np.mean(readings)) - elbow_stop)
        if elbow_preview_only:
            position(4, max(initial_elbow, zeros[3] + math.radians(6.)))
            return readings
        position(4, zeros[3] + math.radians(8.))
    else:
        probe(4, 0., -1)
    if measured is not None and set(measured) == set(range(1, 8)):
        if side != "left" or not all(map(math.isfinite, measured.values())) or abs(math.degrees(zeros[3])-measured[4]) > .15:
            raise ValueError("七轴记录与复测 J4 挡块不一致")
        zeros = np.deg2rad([measured[i] for i in range(1, 8)])
        print(f"{side} J4 复测通过，定位到本轮已测七轴零位", flush=True)
        stiffness[1], damping[1] = 220., 5.
        move(arm, model, side, q, dq, zeros, "七轴标零定位", cancel,
             tolerance_deg=.10, feedback_speed_limit=CALIBRATION_SPEED_LIMIT, hold=hold, precision_trim=True)
        return np.rad2deg(zeros)
    if measured is None:
        shoulder_start = reference[1]
        position(2, shoulder_start + math.radians(5 * sign))
        probe(3, left_stops[2] if left_stops is not None else 90., 1)
        position(3, zeros[2])
        position(2, shoulder_start)
    elif side == "right":
        if set(measured) != {3, 4, 5} or not all(map(math.isfinite, measured.values())):
            raise ValueError("缺少本轮右臂 J3、J4、J5 标定记录")
        if abs(math.degrees(zeros[3]) - measured[4]) > .15:
            raise ValueError("右 J4 挡块与本轮记录不一致")
        for axis in (3, 5):
            zeros[axis - 1] = math.radians(measured[axis])
        position(3, zeros[2])
    else:
        # Only previously verified endpoints from this pre-write calibration job.
        if side != "left" or set(measured) != {3, 4, 5, 6, 7} or not all(map(math.isfinite, measured.values())):
            raise ValueError("缺少本轮左臂 J3–J7 标定记录")
        if abs(math.degrees(zeros[3]) - measured[4]) > .15:
            raise ValueError("复测 J4 挡块与本轮记录不一致")
        for axis in (3, 5, 6, 7):
            zeros[axis-1] = math.radians(measured[axis])
        print(f"{side} J4 复测通过，沿用本轮 J3、J5–J7 的探挡结果", flush=True)
        position(3, zeros[2])
    position(4, zeros[3] + math.pi / 2)
    for axis, stop in ((5, j5_stop_deg), (6, 45.), (7, 90.)):
        if measured is None or axis not in measured:
            probe(axis, left_stops[axis-1] if left_stops is not None else stop, 1)
        position(axis, zeros[axis - 1])
    probe(2, left_stops[1] if left_stops is not None else -10. * sign, -sign)
    position(2, zeros[1])
    position(4, zeros[3] + math.radians(135), fold=side == "left")
    probe(1, left_stops[0] if left_stops is not None else -80. * sign, -sign)
    position(1, zeros[0])
    position(4, zeros[3] + math.pi / 2, fold=side == "left")
    if left_stops is not None:
        position(4, zeros[3] + math.radians(8.), fold=True)
        return np.rad2deg(zeros)
    if side == "left":
        stiffness[1], damping[1] = 220., 5.
    print(f"{side} 七轴计算完成，正在定位到待写零姿态", flush=True)
    move(arm, model, side, q, dq, zeros, "七轴标零定位", cancel,
         tolerance_deg=.10, feedback_speed_limit=CALIBRATION_SPEED_LIMIT, hold=hold, precision_trim=True)
    return np.rad2deg(zeros)
