#pragma once

#include <algorithm>
#include <cmath>

namespace joint_jog {

constexpr double kSpeed = 0.10;   // rad/s
constexpr double kAccel = 0.40;   // rad/s²
constexpr double kTargetTolerance = 0.0001;
constexpr double kEncoderDeadband = 0.0015;
constexpr double kProbeSpeed = 0.03;   // rad/s
constexpr double kProbeTorque = 0.50;  // N·m budget within the speed envelope
constexpr double kProbeSpeedAbort = 0.12;  // rad/s from encoder position
constexpr double kProbeDamping = 1.8;  // drive-side Nm per rad/s
constexpr double kProbeFeedforward = kProbeTorque - kProbeDamping * kProbeSpeedAbort;

inline double probe_torque(int direction, double speed, double dt,
                           double& integral, double previous_torque) {
    const double error = direction * kProbeSpeed - speed;
    integral = std::clamp(integral + 2.0 * error * dt, -kProbeFeedforward, kProbeFeedforward);
    const double requested = std::clamp(integral + 1.0 * error, -kProbeFeedforward, kProbeFeedforward);
    const double slew = 0.10 * dt;
    return std::clamp(requested, previous_torque - slew, previous_torque + slew);
}

inline bool advance(double target, double lower, double upper, double dt,
                    bool brake, double& position, double& velocity) {
    // Slow down within 0.025 rad of the goal, with enough room to brake from kSpeed.
    const double error = target - position;
    const double desired = brake ? 0.0 : std::clamp(error / 0.25, -kSpeed, kSpeed);
    const double delta_v = kAccel * dt;
    velocity += std::clamp(desired - velocity, -delta_v, delta_v);
    const double next = position + velocity * dt;
    if (next < lower || next > upper) {
        position = std::clamp(next, lower, upper);
        velocity = 0.0;
    } else {
        position = next;
    }
    const bool settled = !brake && std::abs(target - position) <= kTargetTolerance &&
                         std::abs(velocity) <= delta_v;
    if (settled) {
        position = target;
        velocity = 0.0;
    }
    return settled;
}

inline double hold_trim(double trim, bool holding, double error, double measured_speed,
                        double dt, double gain, double limit, double gravity_ff, double ff_limit) {
    // Let go of old compensation smoothly when leaving the hold. While holding,
    // only accumulate a small, quiet error outside the encoder deadband.
    if (!holding || std::abs(error) > 0.05) {
        trim -= std::clamp(trim, -limit * dt * 4.0, limit * dt * 4.0);
    } else if (std::abs(measured_speed) < 0.04) {
        const double residual = std::max(0.0, std::abs(error) - kEncoderDeadband);
        trim += gain * dt * std::copysign(residual, error);
    }
    return std::clamp(trim, std::max(-limit, -ff_limit - gravity_ff),
                            std::min(limit, ff_limit - gravity_ff));
}

}  // namespace joint_jog
