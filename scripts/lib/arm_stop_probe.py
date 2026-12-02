"""Direction-specific stop detection, using encoder radians and output torque in Nm."""
import math
from collections import deque


class ProbeError(RuntimeError):
    pass


class StopApproach:
    def __init__(self, start, expected, direction, max_residual, torque_limit,
                 endpoint_window, speed=0.03, damping=1.8, slip_brake=False, retreat=False,
                 pull=False, pull_cap=0.0, pull_speed=0.03, pull_gain=60.0, pull_kp=40.0,
                 pull_timeout=6.0, pull_release=0.10, retreat_floor=0.0, travel_assist=False):
        params = (start, expected, max_residual, torque_limit, endpoint_window, speed, damping)
        if not all(map(math.isfinite, params)):
            raise ValueError("nonfinite probe settings")
        if direction not in (-1, 1) or min(max_residual, torque_limit, endpoint_window, speed, damping) <= 0:
            raise ValueError("invalid probe settings")
        self.direction = direction
        self.start = start
        self.expected = expected
        self.window = endpoint_window
        self.speed = speed
        self.speed_limit = .12
        self.damping = damping
        self.max_residual = max_residual
        self.torque_limit = torque_limit
        self.positions = deque()
        self.target = start
        self.elapsed = 0.0
        self.gravity_trim = 0.0
        self.slip_brake = slip_brake
        self.retreat = retreat
        self.retreat_floor = retreat_floor
        self.filtered_speed = 0.0
        self.breakaway = 0.0
        self.travel_assist = travel_assist
        self.progress_q = start
        self.progress_time = 0.0
        # Leaving a hard stop needs more effort than approaching one: static
        # friction can exceed the approach residual, and the joint must not be
        # allowed to sit against the stop while the stall check fires.
        if pull and not (0 < pull_cap and 0 < pull_speed < 0.12
                         and min(pull_gain, pull_kp, pull_timeout, pull_release) > 0):
            raise ValueError("invalid pull settings")
        self.pull = pull
        self.pull_cap = pull_cap
        self.pull_speed = pull_speed
        self.pull_gain = pull_gain
        self.pull_kp = pull_kp
        self.pull_timeout = pull_timeout
        self.pull_release = pull_release
        self.pull_integral = 0.0
        self.pull_feedforward = 0.0
        self.pull_elapsed = 0.0
        self.pull_released = not pull
        self.torque_probe = False
        self.probe_effort = 0.0
        self.position_kp = self.position_kd = self.position_integral = 0.0

    def position_step(self, q, dq, gravity, dt):
        delta = self.expected - self.target
        self.target += math.copysign(min(abs(delta), self.speed * dt), delta)
        self.target = min(q + .04, max(q - .04, self.target))
        error = self.target - q
        if abs(self.target - self.expected) < .002 and abs(dq) < .035:
            cap = min(1.2, .4 * self.torque_limit)
            self.position_integral = max(-cap, min(cap, self.position_integral + 20 * error * dt))
        torque = gravity + self.position_integral + self.position_kp * error - self.position_kd * dq
        if abs(torque) > self.torque_limit:
            raise ProbeError("return position torque exceeds joint budget")
        return torque, None

    def torque_step(self, q, dq, gravity, dt):
        velocity = self.direction * dq
        target_speed = min(self.speed, .015)
        self.probe_effort = max(0., min(self.max_residual,
                                      self.probe_effort + 18. * (target_speed - velocity) * dt))
        effort = max(-self.max_residual, min(self.max_residual,
                     self.probe_effort - self.damping * max(0., velocity - target_speed)))
        self.target = q
        torque = gravity + self.gravity_trim + self.direction * effort
        if abs(torque) > self.torque_limit:
            raise ProbeError("contact torque exceeds joint budget")
        return torque, self.observe_stop(q, effort)

    def observe_stop(self, q, effort):
        if effort < .94 * self.max_residual:
            self.positions.clear()
            return None
        self.positions.append((self.elapsed, q))
        while len(self.positions) > 1 and self.elapsed - self.positions[1][0] >= .7:
            self.positions.popleft()
        if self.elapsed - self.positions[0][0] >= .7:
            positions = [angle for _, angle in self.positions]
            if max(positions) - min(positions) < .0015:
                if abs(q - self.expected) > self.window:
                    raise ProbeError("stalled before endpoint window")
                return sum(positions) / len(positions)
        return None

    def step(self, q, dq, gravity, dt):
        if not all(map(math.isfinite, (q, dq, gravity, dt))) or not 0 < dt <= 0.05:
            raise ProbeError("invalid feedback or control interval")
        self.elapsed += dt
        if abs(dq) > self.speed_limit:
            raise ProbeError("selected joint overspeed")
        if self.direction * (q - self.expected) > self.window:
            raise ProbeError("exceeded search window")
        if self.pull and not self.pull_released:
            # Regulate the pull-off as a velocity loop. Only the integral
            # builds effort while the shaft is blocked; a proportional term is
            # used solely as a brake above the target speed. This keeps the
            # breakaway step small enough for low-inertia distal joints.
            self.pull_elapsed += dt
            velocity = self.direction * dq
            error = self.pull_speed - velocity
            cap = min(self.pull_cap, self.torque_limit - abs(gravity) - 0.3)
            if cap < 0.2:
                raise ProbeError("pull-off torque budget too small")
            self.pull_integral = min(cap, max(0.0, self.pull_integral + self.pull_gain * error * dt))
            excess = max(0.0, velocity - self.pull_speed)
            # Allow negative effort so the loop can brake a joint that gravity
            # already accelerates away from the stop.
            effort = min(cap, max(-cap, self.pull_integral - self.pull_kp * excess))
            torque = gravity + self.gravity_trim + self.direction * effort
            if abs(torque) > self.torque_limit:
                raise ProbeError("pull-off torque exceeds joint budget")
            if self.direction * (q - self.start) >= self.pull_release:
                # Hand the friction estimate to the position loop instead of
                # dropping to zero effort the instant the shaft moves.
                self.pull_released = True
                self.pull_feedforward = self.pull_integral
                self.pull_integral = 0.0
                self.target = q
            elif self.pull_elapsed > self.pull_timeout:
                raise ProbeError("cannot pull off the stop")
            return torque, None
        travel_time = (abs(self.expected - self.start) + self.window) / self.speed
        if self.slip_brake and self.direction * (q - self.progress_q) >= math.radians(0.20):
            self.progress_time = self.elapsed
            self.progress_q = q
        if self.slip_brake and abs(self.expected - q) > self.window and self.elapsed - self.progress_time > 15:
            raise ProbeError("no sustained progress outside endpoint window")
        if self.elapsed > travel_time * (10 if self.slip_brake else 1) + 45:
            raise ProbeError("approach timed out")
        if self.position_kp:
            return self.position_step(q, dq, gravity, dt)
        if self.torque_probe:
            return self.torque_step(q, dq, gravity, dt)
        # Bound accumulated position error, including when gravity is underestimated.
        stiffness = self.max_residual / 0.04
        if self.slip_brake:
            self.filtered_speed += dt / (0.025 + dt) * (dq - self.filtered_speed)
        endpoint_distance = abs(self.expected - q)
        # Away from either anticipated stop, build a small additional effort
        # only after the ordinary tracking torque has saturated. Release it
        # at breakaway, and decay it to zero before entering the contact window.
        allowance = min(0.65, max(0.0, (endpoint_distance - self.window) * 3.0))
        assist_lead = .038
        if self.retreat:
            # Retreat and home both move clear of a stop. Allow more
            # correction for uncertain gravity until just before the goal.
            allowance = min(1.6, max(0.0, endpoint_distance * 45.0))
            allowance = max(allowance, self.retreat_floor)
            assist_lead = min(assist_lead, .8 * endpoint_distance)
        if self.travel_assist:
            # Integrate velocity error during free travel. Retain the friction
            # estimate at tracking speed and unwind when the joint accelerates.
            margin = endpoint_distance - self.window - math.radians(1)
            allowance = min(1.25, max(0., 3. * margin))
            error = self.speed - self.direction * self.filtered_speed
            rate = max(-3., min(.35, 16. * error))
            if self.direction * (self.target - q) < .02:
                rate = min(0., rate)
            self.breakaway = min(allowance, max(0., self.breakaway + rate * dt))
        elif (self.slip_brake and allowance and abs(self.filtered_speed) < 0.009
                and self.direction * (self.target - q) >= assist_lead):
            self.breakaway = min(allowance, self.breakaway + 0.20 * dt)
        else:
            release_rate = 3.0 if abs(dq) > self.speed + .025 else .65
            self.breakaway = max(0.0, min(allowance, self.breakaway - release_rate * dt))
        self.target += self.direction * self.speed * dt
        self.target = min(q + 0.04, max(q - 0.04, self.target))
        excess_speed = max(0.0, abs(dq) - (self.speed + .02)) if self.slip_brake else 0.0
        if excess_speed:
            # Bleed accumulated lead while braking; resetting the target to
            # the encoder caused a full unload/reload cycle at low speed.
            lead = self.target - q
            bleed = (self.speed + min(.20, 4.0 * excess_speed)) * dt
            self.target -= math.copysign(min(abs(lead), bleed), lead)
        residual = stiffness * (self.target - q) - self.damping * dq
        residual = min(self.max_residual, max(-self.max_residual, residual))
        # Learn a slowly varying model bias only while the shaft is moving
        # freely, outside the contact window. Freeze it before either a
        # stall or a candidate contact can wind it up.
        outside_window = abs(self.expected - q) > self.window
        if outside_window and 0.008 < self.direction * dq < 0.06:
            trim_limit = min(self.max_residual + 0.15 * abs(gravity), 1.5)
            adjustment = (residual - self.direction * 0.12) * dt * 0.5
            self.gravity_trim = max(-trim_limit, min(trim_limit, self.gravity_trim + adjustment))
        brake_effort = max(24.0 * excess_speed, 10.0 * max(0., abs(self.filtered_speed) - 0.025))
        brake = math.copysign(min(.65, brake_effort), dq if excess_speed else self.filtered_speed)
        # Keep the breakaway friction estimate as a feedforward through the
        # move, tapering it out before the goal so it cannot push past it.
        remaining = max(0.0, self.direction * (self.expected - q))
        feedforward = self.pull_feedforward * min(1.0, remaining / 0.15)
        torque = gravity + self.gravity_trim + residual + self.direction * (self.breakaway + feedforward) - brake
        if abs(torque) > self.torque_limit:
            raise ProbeError("gravity plus contact torque exceeds joint budget")
        pending_breakaway = self.slip_brake and self.breakaway < allowance - 0.005
        if excess_speed or pending_breakaway or feedforward > 0.05:
            self.positions.clear()
            return torque, None
        return torque, self.observe_stop(q, self.direction * residual)


ARM_TORQUE_LIMITS = (20, 20, 7, 7, 2, 2, 2)
ARM_HOLD_KP = (55, 55, 42, 42, 30, 24, 24)
ARM_HOLD_KD = (2.5, 2.5, 1.8, 1.8, .9, .7, .7)


def arm_approach(idx, start, goal, direction, side, retreat=False, pull=False):
    proximal = idx in (0, 1, 3)
    return StopApproach(start, goal, direction, .75 if proximal else .5, ARM_TORQUE_LIMITS[idx],
                        math.radians(5 if side == "right" else 15),
                        speed=.015 if proximal else .03, damping=(6, 6, 1.8, 2.5, 1.8, 1.8, 1.8)[idx],
                        slip_brake=idx == 0, retreat=retreat and idx == 0,
                        travel_assist=idx == 0 and side == "right" and not retreat and not pull,
                        pull=pull, pull_cap=(3.0, 3.0, 1.2, 1.2, 0.8, 0.8, 0.8)[idx],
                        pull_gain=(25, 60, 30, 30, 15, 15, 15)[idx], pull_kp=20.0,
                        pull_speed=.02 if idx == 0 else .03, pull_timeout=18. if idx == 0 else 6.,
                        pull_release=min(0.08, abs(goal - start)))
