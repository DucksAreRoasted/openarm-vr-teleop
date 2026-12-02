#pragma once

#include <controller/gripper_follow.hpp>
#include <controller/replay_feedback.hpp>
#include <controller/gripper_events.hpp>
#include <controller/s_curve.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

class TeachingTrajectory {
public:
    using Pose = std::array<double, 16>;
    struct Sample { double time; Pose position{}, velocity{}; };
    void load(const std::string& path) {
        frames_.clear();
        bound_control_points_ = false;
        events_ = {};
        std::ifstream file(path);
        if (!file) throw std::runtime_error("cannot open trajectory: " + path);
        std::string line;
        if (!std::getline(file, line)) throw std::runtime_error("empty trajectory");
        const auto header = split(line);
        const size_t stride = header.size() == 49 ? 3 : header.size() == 33 ? 2 : 0;
        if (!stride || header[0] != "time") throw std::runtime_error("expected dual-arm time,q0,dq0,...,q15,dq15 CSV");
        for (size_t i = 0; i < 16; ++i) {
            if (header[1+i*stride] != "q"+std::to_string(i) ||
                header[2+i*stride] != "dq"+std::to_string(i) ||
                (stride == 3 && header[3+i*stride] != "tau"+std::to_string(i))) {
                throw std::runtime_error("trajectory columns must be left 8, then right 8");
            }
        }
        size_t row = 1;
        while (std::getline(file, line)) {
            ++row;
            if (line.empty() || line == "\r") continue;
            try {
                const auto cells = split(line);
                if (cells.size() != header.size()) throw std::runtime_error("wrong column count");
                std::vector<double> values;
                for (const auto& cell : cells) {
                    size_t end = 0;
                    const double value = std::stod(cell, &end);
                    if (end != cell.size() || !std::isfinite(value)) throw std::runtime_error("invalid numeric value");
                    values.push_back(value);
                }
                Sample frame{values[0]};
                if (frame.time < 0 || (!frames_.empty() && frame.time <= frames_.back().time)) {
                    throw std::runtime_error("timestamps must increase strictly");
                }
                for (size_t i = 0; i < 16; ++i) frame.position[i] = values[1+i*stride];
                frames_.push_back(frame);
            } catch (const std::exception& error) {
                throw std::runtime_error("CSV row " + std::to_string(row) + ": " + error.what());
            }
        }
        if (frames_.size() < 2) throw std::runtime_error("trajectory needs at least two frames");
        invalidate_spline();
        const double start = frames_.front().time;
        for (auto& frame : frames_) frame.time -= start;
        for (size_t n = 1; n < frames_.size(); ++n) for (size_t i = 0; i < 16; ++i) {
            if (!std::isfinite((frames_[n].position[i]-frames_[n-1].position[i]) /
                              (frames_[n].time-frames_[n-1].time))) {
                throw std::runtime_error("trajectory segment velocity overflow");
            }
        }
    }
    // Nominal stroke is −0.98..0.62 rad (open..closed), or 0..0.044 m in simulation.
    // Encoder readings can sit a few degrees past a stop; clamp those onto the
    // stroke. A larger miss is a unit or recording error and is still rejected.
    size_t convert_grippers(bool source_meters, bool simulation) {
        // Free-drag motor feedback can pass the commanded open stop. Accept it
        // only while the stop is reachable within the follower deflection limit.
        const double open_tolerance = source_meters ? 0.002 : GripperFollow::max_motor_deflection_rad;
        const double closed_tolerance = source_meters ? 0.002 : 0.08;
        size_t clamped = 0;
        for (auto& frame : frames_) for (size_t i : {7u, 15u}) {
            const double lo = source_meters ? 0 : -.98, hi = source_meters ? .044 : .62;
            double q = frame.position[i];
            if (q < lo - open_tolerance || q > hi + closed_tolerance) {
                throw std::runtime_error(std::string(i == 7 ? "left" : "right") +
                    " gripper outside selected source units/stroke at t=" + std::to_string(frame.time) +
                    " s: q=" + std::to_string(q) + (source_meters ? " m" : " rad") +
                    " accepted=[" + std::to_string(lo - open_tolerance) + "," +
                    std::to_string(hi + closed_tolerance) + "]");
            }
            if (q < lo || q > hi) {
                q = std::clamp(q, lo, hi);
                ++clamped;
            }
            if (source_meters != simulation) {
                const double ratio = (q - lo) / (hi - lo);
                frame.position[i] = simulation ? .044 * ratio : -.98 + 1.6 * ratio;
            } else {
                frame.position[i] = q;
            }
        }
        invalidate_spline();
        return clamped;
    }
    void use_gripper_events(bool meters, bool simulation, const std::array<GripperEvents::Initial,2>& initial) {
        for (auto& frame : frames_) {
            for (size_t side = 0; side < 2; ++side) {
                double& q = frame.position[8*side+7];
                const double closure = meters ? q / .044 : (q + .98) / 1.6;
                try {
                    events_[side].observe(frame.time, closure, initial[side],
                                          simulation ? 0 : -.98, simulation ? .044 : .62);
                } catch (const std::runtime_error& error) {
                    throw std::runtime_error(std::string(side ? "右夹爪：" : "左夹爪：") + error.what());
                }
                q = events_[side].sample(frame.time).position;
            }
        }
        invalidate_spline();
    }
    const auto& gripper_events() const { return events_; }
    size_t validate_limits(const Pose& lower, const Pose& upper) {
        size_t normalized = 0;
        for (size_t row = 0; row < frames_.size(); ++row) for (size_t i = 0; i < 16; ++i) {
            const double q = frames_[row].position[i];
            // Drag teaching stores raw encoder readings, which can sit a fraction
            // of a degree past the URDF stop. Clamp that back onto the bound.
            // Larger violations are still rejected. Grippers stay exact.
            const double tolerance = i%8 == 7 ? 0 : 0.01;
            if (q < lower[i] || q > upper[i]) {
                if (q >= lower[i]-tolerance && q <= upper[i]+tolerance) {
                    frames_[row].position[i] = std::clamp(q, lower[i], upper[i]);
                    ++normalized;
                    continue;
                }
                throw std::runtime_error("frame " + std::to_string(row+1) +
                    (i < 8 ? " left joint " : " right joint ") + std::to_string(i%8+1) +
                    " outside replay joint limits: q=" + std::to_string(q) + " limits=[" +
                    std::to_string(lower[i]) + "," + std::to_string(upper[i]) + "]");
            }
        }
        invalidate_spline();
        return normalized;
    }
    // Clamped cubic through every recorded joint position. Knot times stay put,
    // so playback speed matches the recording. End velocity is 0; interior
    // velocity is continuous. The 5 ms replay loop samples this directly.
    Sample sample(double time) const {
        auto result = sample_recording(time);
        for (size_t side = 0; side < 2; ++side) {
            if (events_[side].events.empty()) continue;
            const auto grip = events_[side].sample(time);
            result.position[side*8+7] = grip.position;
            result.velocity[side*8+7] = grip.velocity;
        }
        return result;
    }
private:
    Sample sample_recording(double time) const {
        if (frames_.empty() || !std::isfinite(time)) throw std::runtime_error("invalid replay sample");
        ensure_spline();
        if (time <= 0) return endpoint(frames_.front());
        if (time >= frames_.back().time) return endpoint(frames_.back());
        auto high = std::upper_bound(frames_.begin(), frames_.end(), time,
                                    [](double t, const Sample& frame) { return t < frame.time; });
        const auto& b = *high;
        const auto& a = *(high-1);
        const size_t index = static_cast<size_t>(high - frames_.begin() - 1);
        const double span = b.time - a.time;
        const double mix = (time - a.time) / span;
        Sample out{time};
        for (size_t i = 0; i < 16; ++i) {
            openarm::scurve::cubic_hermite(a.position[i], b.position[i], slopes_[i][index],
                                           slopes_[i][index + 1], span, mix,
                                           &out.position[i], &out.velocity[i]);
            if (out.position[i] < joint_min_[i] || out.position[i] > joint_max_[i]) {
                out.position[i] = std::clamp(out.position[i], joint_min_[i], joint_max_[i]);
                out.velocity[i] = 0;
            }
        }
        return out;
    }
public:
    double duration() const {
        double end = frames_.back().time;
        for (const auto& jaw : events_) {
            if (!jaw.events.empty()) end = std::max(end, jaw.events.back().time + jaw.events.back().duration);
        }
        return end;
    }
    // Fit a smooth timing path to measured positions. A shorter knot spacing is
    // retained locally wherever the fit would exceed the encoder-space tolerance.
    TeachingTrajectory timing_path(double tolerance) const {
        TeachingTrajectory fit;
        fit.events_ = events_;
        fit.bound_control_points_ = true;
        // Small encoder fluctuations at a knot can dominate the curvature
        // (and hence timing) of both arms. Average in source time, keeping
        // endpoints exact and every retained knot inside the original fit budget.
        ensure_spline();
        auto filtered = frames_;
        constexpr double radius = .05;
        size_t first = 0;
        for (size_t i = 1; i+1 < size(); ++i) {
            const double t = frames_[i].time;
            while (frames_[first].time < t-radius) ++first;
            Pose sum{};
            double weights = 0;
            for (size_t k = first; k < size() && frames_[k].time < t+radius; ++k) {
                const double width = std::min(t+radius, k+1<size() ? (frames_[k+1].time+frames_[k].time)*.5 : frames_[k].time)
                                   - std::max(t-radius, k>0 ? (frames_[k-1].time+frames_[k].time)*.5 : frames_[k].time);
                const double weight = width*(1-std::abs(frames_[k].time-t)/radius);
                for (size_t j=0; j<16; ++j) sum[j] += weight*frames_[k].position[j];
                weights += weight;
            }
            if (weights <= 0) continue;
            for (size_t j=0; j<16; ++j) {
                if (j%8==7) continue;
                const double raw = frames_[i].position[j];
                filtered[i].position[j] = std::clamp(sum[j]/weights, std::max(joint_min_[j], raw-.7*tolerance),
                                                     std::min(joint_max_[j], raw+.7*tolerance));
            }
        }
        std::vector<size_t> knots{0};
        for (size_t i = 1; i+1 < size(); ++i) {
            if (frames_[i].time - frames_[knots.back()].time >= .15) knots.push_back(i);
        }
        knots.push_back(size()-1);
        for (;;) {
            fit.frames_.clear();
            for (size_t i : knots) fit.frames_.push_back(filtered[i]);
            fit.invalidate_spline();
            std::vector<size_t> next{0};
            for (size_t k = 1; k < knots.size(); ++k) {
                size_t split = 0;
                double worst = tolerance;
                for (size_t i = knots[k-1]+1; i < knots[k]; ++i) {
                    const auto approx = fit.sample_recording(frames_[i].time);
                    for (size_t j = 0; j < 16; ++j) {
                        if (j%8 == 7) continue;
                        const double error = std::abs(approx.position[j]-frames_[i].position[j]);
                        if (error > worst) { worst = error; split = i; }
                    }
                }
                if (split) next.push_back(split);
                next.push_back(knots[k]);
            }
            if (next.size() == knots.size()) return fit;
            knots.swap(next);
        }
    }
    const Sample& knot(size_t i) const { return frames_.at(i); }
    double knot_slope(size_t i, size_t j) const { ensure_spline(); return slopes_[j][i]; }
    size_t size() const { return frames_.size(); }
private:
    static std::vector<std::string> split(const std::string& line) {
        std::vector<std::string> cells;
        std::stringstream stream(line);
        std::string cell;
        while (std::getline(stream, cell, ',')) {
            const auto begin = cell.find_first_not_of(" \t\r");
            const auto end = cell.find_last_not_of(" \t\r");
            cells.push_back(begin == std::string::npos ? "" : cell.substr(begin, end-begin+1));
        }
        if (!line.empty() && line.back() == ',') cells.emplace_back();
        return cells;
    }
    void invalidate_spline() const {
        for (auto& slope : slopes_) slope.clear();
    }
    static Sample endpoint(Sample frame) {
        frame.velocity.fill(0);
        return frame;
    }
    void ensure_spline() const {
        if (slopes_[0].size() == frames_.size()) return;
        std::vector<double> times(frames_.size());
        for (size_t joint = 0; joint < 16; ++joint) {
            joint_min_[joint] = frames_.front().position[joint];
            joint_max_[joint] = joint_min_[joint];
        }
        for (size_t row = 0; row < frames_.size(); ++row) {
            times[row] = frames_[row].time;
            for (size_t joint = 0; joint < 16; ++joint) {
                joint_min_[joint] = std::min(joint_min_[joint], frames_[row].position[joint]);
                joint_max_[joint] = std::max(joint_max_[joint], frames_[row].position[joint]);
            }
        }
        for (size_t joint = 0; joint < 16; ++joint) {
            std::vector<double> values(frames_.size());
            for (size_t row = 0; row < frames_.size(); ++row) values[row] = frames_[row].position[joint];
            auto& slope = slopes_[joint];
            slope = openarm::scurve::clamped_cubic_slopes(times, values);
            if (bound_control_points_) {
                for (size_t i = 1; i < values.size(); ++i) {
                    // Ordered Bezier controls keep each monotone move between its
                    // own endpoints and force zero slope at a direction reversal.
                    const double secant = (values[i]-values[i-1])/(times[i]-times[i-1]);
                    for (size_t k : {i-1,i}) {
                        if (slope[k]*secant <= 0) slope[k] = 0;
                    }
                    const double sum = std::abs(slope[i-1])+std::abs(slope[i]);
                    if (sum > 3*std::abs(secant)) {
                        const double scale = 3*std::abs(secant)/sum;
                        slope[i-1] *= scale;
                        slope[i] *= scale;
                    }
                }
            }
        }
    }
    bool bound_control_points_ = false;
    std::array<GripperEvents,2> events_;
    std::vector<Sample> frames_;
    mutable std::array<std::vector<double>, 16> slopes_{};
    mutable Pose joint_min_{}, joint_max_{};
};

class TeachingReplayReference {
public:
    using Pose = TeachingTrajectory::Pose;
    TeachingReplayReference(Pose initial, Pose lower, Pose upper)
        : position_(initial), lower_(lower), upper_(upper) {}
    // Send coordinated path samples through the common follower, preserving its
    // torque, feedback and gripper contact checks.
    void follow_path(const TeachingTrajectory::Sample& goal, const Pose& measured,
                        const Pose& measured_velocity, double dt) {
        if (!std::isfinite(dt) || dt <= 0 || dt > .05) throw std::runtime_error("replay servo deadline missed");
        for (size_t i = 0; i < 16; ++i) {
            if (!std::isfinite(goal.position[i]) || !std::isfinite(goal.velocity[i]) ||
                goal.position[i] < lower_[i] || goal.position[i] > upper_[i]) {
                throw std::runtime_error("invalid timed path reference");
            }
        }
        position_ = goal.position;
        velocity_ = goal.velocity;
        follow_grippers(goal, measured, measured_velocity, dt);
    }
    void step(const TeachingTrajectory::Sample& goal, const Pose& measured,
              const Pose& measured_velocity, double dt, bool aligning) {
        if (!std::isfinite(dt) || dt <= 0 || dt > .05) throw std::runtime_error("replay servo deadline missed");
        for (size_t i = 0; i < 16; ++i) {
            if (!std::isfinite(goal.position[i]) || !std::isfinite(goal.velocity[i]) ||
                !std::isfinite(measured[i]) || !std::isfinite(measured_velocity[i]) ||
                goal.position[i] < lower_[i] || goal.position[i] > upper_[i]) {
                throw std::runtime_error("invalid replay reference");
            }
            const bool grip = i%8 == 7;
            const double vmax = aligning ? .3 : grip ? 1.0 : .6;
            const double amax = aligning ? .6 : grip ? 4.0 : 1.2;
            const double desired = std::clamp((aligning ? 0 : goal.velocity[i]) +
                (aligning ? 2 : 8)*(goal.position[i]-position_[i]), -vmax, vmax);
            velocity_[i] += std::clamp(desired-velocity_[i], -amax*dt, amax*dt);
            const double next = position_[i]+velocity_[i]*dt;
            position_[i] = std::clamp(next, lower_[i], upper_[i]);
            if (next != position_[i]) velocity_[i] = 0;
        }
        follow_grippers(goal, measured, measured_velocity, dt);
    }
    const Pose& position() const { return position_; }
    const Pose& velocity() const { return velocity_; }
private:
    void follow_grippers(const TeachingTrajectory::Sample& goal, const Pose& measured,
                         const Pose& measured_velocity, double dt) {
        for (size_t arm = 0; arm < 2; ++arm) {
            const size_t i = arm*8+7;
            const auto command = grippers_[arm].step(goal.position[i], position_[i], velocity_[i],
                measured[i], measured_velocity[i], lower_[i], upper_[i], dt);
            position_[i] = command.position; velocity_[i] = command.velocity;
        }
    }
    Pose position_, lower_, upper_, velocity_{};
    std::array<GripperFollow, 2> grippers_;
};
