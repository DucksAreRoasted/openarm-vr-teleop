import math
import unittest

from scripts.lib.arm_stop_probe import ProbeError, StopApproach


class StopApproachTests(unittest.TestCase):
    def probe(self, expected=1.0, direction=1):
        return StopApproach(0, expected, direction, 0.5, 7, math.radians(5))

    def test_early_stall_is_rejected(self):
        probe = self.probe()
        with self.assertRaisesRegex(ProbeError, "before endpoint"):
            for _ in range(400):
                probe.step(0, 0, 0.2, 0.01)

    def test_static_stall_does_not_wind_up_gravity_compensation(self):
        probe = self.probe()
        for _ in range(50):
            probe.step(0, 0, 4, 0.01)
        self.assertEqual(probe.gravity_trim, 0)

    def test_stationary_endpoint_requires_sustained_directional_load(self):
        for direction in (-1, 1):
            probe = self.probe(expected=0, direction=direction)
            for _ in range(100):
                self.assertIsNone(probe.step(0, 0, 0.2, 0.01)[1])
            for _ in range(200):
                _, contact = probe.step(0, 0, 0.2, 0.01)
                if contact is not None:
                    break
            self.assertEqual(contact, 0)

    def test_excessive_torque_speed_and_stale_step_rejected(self):
        for q, dq, gravity, dt in [(0, 0, 8, .01), (0, .2, 0, .01), (0, 0, 0, .1),
                                    (float("nan"), 0, 0, .01)]:
            with self.assertRaises(ProbeError):
                self.probe().step(q, dq, gravity, dt)

    def test_j1_brakes_after_breakaway_without_counting_contact(self):
        probe = StopApproach(0, 1, 1, 0.75, 20, 0.1, speed=.015, slip_brake=True)
        for _ in range(100):
            probe.step(0, 0, 0, 0.01)
        torque, contact = probe.step(0.001, 0.06, 0, 0.01)
        self.assertLess(torque, 0)
        self.assertGreater(probe.target, .001)
        self.assertLess(probe.target - .001, .04)
        self.assertIsNone(contact)

    def test_j1_breakaway_effort_ends_at_endpoint_window(self):
        probe = StopApproach(0, 1, 1, 0.75, 20, 0.1, slip_brake=True)
        for _ in range(420):
            torque, contact = probe.step(0, 0, 0, 0.01)
        self.assertGreater(torque, 0.75)
        self.assertLessEqual(torque, 1.4)
        self.assertIsNone(contact)
        probe.target = 0.99
        torque, contact = probe.step(0.95, 0, 0, 0.01)
        self.assertAlmostEqual(torque, 0.75)
        self.assertIsNone(contact)

    def test_j1_retreat_can_correct_gravity_without_raising_contact_torque(self):
        goal = math.radians(6)
        probe = StopApproach(0, goal, 1, 0.75, 20, math.radians(5),
                             slip_brake=True, retreat=True)
        for _ in range(800):
            torque, contact = probe.step(0, 0, -12, .01)
        self.assertGreater(torque, -10.4)
        self.assertLessEqual(torque, -9.65)
        self.assertIsNone(contact)

    def test_torque_probe_caps_push_and_does_not_lead_the_encoder(self):
        probe = self.probe(expected=0)
        probe.torque_probe = True
        for _ in range(300):
            torque, stop = probe.step(0, 0, 3, .01)
            self.assertLessEqual(torque, 3.5)
            self.assertEqual(probe.target, 0)
        self.assertEqual(stop, 0)

    def test_position_return_can_correct_an_overshoot(self):
        probe = self.probe(expected=0, direction=1)
        probe.position_kp, probe.position_kd = 30, 2
        torque, stop = probe.step(.002, 0, 0, .01)
        self.assertLess(torque, 0)
        self.assertIsNone(stop)


def step_plant(q, dq, torque, dt, friction, inertia=0.5, viscous=0.2):
    """Coulomb friction plant used to exercise pull-off without MuJoCo."""
    if abs(dq) < 0.005:
        if abs(torque) <= friction:
            return q, 0.0
        direction = math.copysign(1.0, torque)
    else:
        direction = math.copysign(1.0, dq)
    dq += (torque - direction * friction - viscous * dq) / inertia * dt
    q += dq * dt
    if abs(dq) < 0.005 and abs(torque) <= friction:
        dq = 0.0
    return q, dq


class PullOffTests(unittest.TestCase):
    def test_pull_off_overcomes_static_friction_and_does_not_report_contact(self):
        probe = StopApproach(0, 1, 1, 0.75, 20, 0.1, pull=True, pull_cap=3.0)
        q = dq = 0.0
        for _ in range(500):
            torque, contact = probe.step(q, dq, 0.0, 0.01)
            self.assertIsNone(contact)
            q, dq = step_plant(q, dq, torque, 0.01, friction=1.2)
            if probe.pull_released and q > 0.03:
                break
        self.assertTrue(probe.pull_released)
        self.assertGreater(q, 0.03)
        self.assertLess(abs(dq), 0.12)

    def test_pull_off_works_in_the_negative_direction(self):
        probe = StopApproach(0, -1, -1, 0.75, 20, 0.1, pull=True, pull_cap=3.0)
        q = dq = 0.0
        for _ in range(500):
            torque, _ = probe.step(q, dq, 0.0, 0.01)
            q, dq = step_plant(q, dq, torque, 0.01, friction=1.2)
            if probe.pull_released and q < -0.03:
                break
        self.assertTrue(probe.pull_released)
        self.assertLess(q, -0.03)

    def test_pull_off_aborts_when_effort_cannot_reach_friction(self):
        probe = StopApproach(0, 1, 1, 0.75, 20, 0.1, pull=True, pull_cap=0.5)
        with self.assertRaisesRegex(ProbeError, "cannot pull off"):
            for _ in range(800):
                torque, contact = probe.step(0, 0, 0.0, 0.01)
                self.assertIsNone(contact)
                step_plant(0, 0, torque, 0.01, friction=1.2)

    def test_pull_off_rejects_pose_that_leaves_no_torque_budget(self):
        probe = StopApproach(0, 1, 1, 0.75, 20, 0.1, pull=True, pull_cap=3.0)
        with self.assertRaisesRegex(ProbeError, "budget too small"):
            probe.step(0, 0, 19.8, 0.01)
