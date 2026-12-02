#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

// An event stores the ramp it starts. Sampling is independent of playback order,
// so seeking, pausing and repeating use exactly the same gripper commands.
class GripperEvents {
public:
    enum class Initial { Auto, Open, Grip };
    struct Event { double time, from, to, duration; bool grip; };
    struct Command { double position, velocity; };

    void observe(double t, double closure, Initial initial, double open, double closed) {
        // closure is 0 at nominal full opening and 1 at nominal full closing.
        constexpr double open_threshold = .30, grip_threshold = .55;
        if (events.empty()) {
            if (initial == Initial::Auto && closure > open_threshold && closure < grip_threshold)
                initial_between = true;
            const bool grip = initial == Initial::Grip || (initial == Initial::Auto && closure >= grip_threshold);
            const double pos = initial_between ? open + closure * (closed - open) : grip ? closed : open;
            extreme = previous = older = closure;
            previous_time = t;
            events.push_back({t, pos, pos, 0, grip});
            return;
        }

        // A three-sample median prevents a single bad encoder reading from
        // becoming the turning point against which a later stroke is measured.
        const double filtered = std::clamp(previous, std::min(older, closure), std::max(older, closure));
        const double time = previous_time;
        older = previous;
        previous = closure;
        previous_time = t;

        bool grip = events.back().grip;
        if (events.size() == 1 && initial_between) {
            // Keep the recorded opening until the first confirmed movement in either direction.
            const double start = (events.front().from - open) / (closed - open);
            grip = filtered < start;
            if (grip != opening_candidate) {
                onset = confirmed_since = -1;
                progress = 0;
            }
            opening_candidate = grip;
            extreme = start;
        }
        extreme = grip ? std::max(extreme, filtered) : std::min(extreme, filtered);
        const double travel = grip ? extreme - filtered : filtered - extreme;
        // All distances are fractions of the nominal stroke, independent of CSV units.
        constexpr double onset_distance = .025;
        constexpr double event_distance = .10;
        constexpr double confirm_seconds = .10;
        if (travel < onset_distance) {
            onset = -1;
            confirmed_since = -1;
            progress = 0;
            return;
        }
        if (onset < 0 || travel > progress + .005) {
            // A small adjustment may be followed by a long pause. Do not
            // backdate a later full stroke to that earlier adjustment.
            if (onset < 0 || time - progress_time > .30) onset = time;
            progress = travel;
            progress_time = time;
        }
        if (travel < event_distance) {
            confirmed_since = -1;
            return;
        }
        if (confirmed_since < 0) confirmed_since = time;
        if (time - confirmed_since < confirm_seconds) return;

        const double from = sample(onset).position;
        const double to = grip ? open : closed;
        const double duration = 2.4 * std::abs(to - from) / (closed - open);
        events.push_back({onset, from, to, duration, !grip});
        extreme = filtered;
        onset = confirmed_since = -1;
        progress = 0;
    }
    Command sample(double t) const {
        const auto next = std::upper_bound(events.begin(), events.end(), t,
            [](double value, const Event& e) { return value < e.time; });
        const Event& e = next == events.begin() ? events.front() : *(next - 1);
        if (e.duration == 0 || t >= e.time + e.duration) return {e.to, 0};
        const double u = std::clamp((t - e.time) / e.duration, 0., 1.);
        return {e.from + (e.to - e.from) * u*u*(3-2*u),
                (e.to - e.from) * 6*u*(1-u) / e.duration};
    }
    bool initial_between = false;
    std::vector<Event> events;
private:
    bool opening_candidate = false;
    double extreme = 0;
    double older = 0, previous = 0, previous_time = 0;
    double onset = -1, confirmed_since = -1;
    double progress = 0, progress_time = 0;
};
