#pragma once

#include <controller/teaching_replay.hpp>

// Time-scale the recorded spline without independently moving any joint.
// Bound the quadratic joint velocities across each cubic segment.
class ReplayPathClock {
public:
    struct Instant { double source, rate; };

    ReplayPathClock(const TeachingTrajectory& path, double speed, bool recorded_timing = false)
        : recorded_speed_(recorded_timing ? speed : 0), source_duration_(path.duration()) {
        if (!std::isfinite(speed) || speed <= 0 || speed > 1)
            throw std::runtime_error("invalid recording playback speed");
        if (recorded_timing) {
            // Check the extrema of each cubic's quadratic velocity before enabling.
            for (size_t i=1; i<path.size(); ++i) {
                const auto& a = path.knot(i-1);
                const auto& b = path.knot(i);
                for (size_t j=0; j<16; ++j) {
                    if (j%8==7) continue;
                    const double u = path.knot_slope(i-1,j), v = path.knot_slope(i,j);
                    const double m = 3*(b.position[j]-a.position[j])/(b.time-a.time)-u-v;
                    double peak = std::max(std::abs(u),std::abs(v));
                    const double curvature = u-2*m+v;
                    if (curvature != 0) {
                        const double t = (u-m)/curvature;
                        if (t>0 && t<1) peak = std::max(peak,std::abs((1-t)*(1-t)*u+2*t*(1-t)*m+t*t*v));
                    }
                    if (speed*peak > replay_recording_speed_limit(j%8))
                        throw std::runtime_error(std::string("VR recorded speed exceeds command limit: ") +
                            (j<8 ? "left J" : "right J") + std::to_string(j%8+1) +
                            " at " + std::to_string(a.time) + " s; reduce playback speed");
                }
            }
            return;
        }
        nodes_.push_back({0, speed*speed, 0});
        std::vector<BrakeSegment> segments;
        size_t window_begin = 0;
        for (size_t i = 1; i < path.size(); ++i) {
            const auto& a = path.knot(i-1);
            const auto& b = path.knot(i);
            const double span = b.time-a.time;
            // Subdivide the quadratic velocity curve analytically so slow
            // corners only constrain their immediate neighbourhood.
            const int pieces = std::clamp(static_cast<int>(std::min(16.,std::ceil(span/.005))), 1, 16);
            const double ds = span/pieces;
            // Evaluate direction changes separately for each timing subinterval.
            // The output smoother blends samples up to 2*half_window apart.
            // Protect both braking directions where its samples can span a turn.
            for (int k = 0; k < pieces; ++k) {
                const double window_start = a.time + k*ds - 2*half_window;
                const double window_end = a.time + (k+1)*ds + 2*half_window;
                while (window_begin+1 < i && path.knot(window_begin+1).time < window_start)
                    ++window_begin;
                std::array<bool,16> positive{}, negative{};
                for (size_t n=window_begin+1; n<path.size() && path.knot(n-1).time <= window_end; ++n) {
                    for (size_t j=0; j<16; ++j) {
                        const double delta = path.knot(n).position[j]-path.knot(n-1).position[j];
                        positive[j] = positive[j] || delta>0;
                        negative[j] = negative[j] || delta<0;
                    }
                }
                BrakeSegment segment;
                double cap = speed;
                for (size_t j = 0; j < 16; ++j) {
                    if (j%8 == 7) continue;
                    const double d0 = path.knot_slope(i-1,j), d1 = path.knot_slope(i,j);
                    const double dm = 3*(b.position[j]-a.position[j])/span-d0-d1;
                    auto velocity = [&](double t) {
                        return (1-t)*(1-t)*d0 + 2*t*(1-t)*dm + t*t*d1;
                    };
                    const double u = velocity(double(k)/pieces), v = velocity(double(k+1)/pieces);
                    const double m = 2*velocity((k+.5)/pieces)-.5*(u+v);
                    const double slope = std::max({std::abs(u), std::abs(m), std::abs(v)});
                    if (slope > 0) cap = std::min(cap, replay_recording_speed_limit(j%8)/slope);
                    // For squared clock rates x,y, q_ddot=q_ss*r^2+q_s*r_dot.
                    // Its three Bernstein coefficients bound braking throughout
                    // this interval, including points between servo samples.
                    const double l = 2*(m-u)/ds, r = 2*(v-m)/ds;
                    for (const auto sign : {-1,1}) {
                        if (!(sign<0 ? positive[j] : negative[j])) continue;
                        const double limit = planned_fraction*braking_limit(j);
                        segment.add(sign*(l-u/(2*ds)), sign*u/(2*ds), limit);
                        segment.add(sign*(r/2-m/(2*ds)), sign*(l/2+m/(2*ds)), limit);
                        segment.add(-sign*v/(2*ds), sign*(r+v/(2*ds)), limit);
                    }
                }
                segments.push_back(std::move(segment));
                nodes_.back().rate = std::min(nodes_.back().rate, cap*cap);
                nodes_.push_back({k+1 == pieces ? b.time : a.time+(k+1)*ds, cap*cap, 0});
            }
        }
        if (path.duration() > nodes_.back().source) {
            segments.emplace_back();
            nodes_.push_back({path.duration(), speed*speed, 0});
        }
        // Back-propagate the set of entry speeds from which every downstream
        // turn remains reachable; then select the fastest reachable exits.
        for (size_t i=segments.size(); i>0; --i) {
            auto& entry = nodes_[i-1].rate;
            const double exit = nodes_[i].rate;
            if (segments[i-1].max_exit(entry, exit)>=0) continue;
            double low=0, high=entry;
            for (int n=0; n<48; ++n) {
                const double mid=.5*(low+high);
                if (segments[i-1].max_exit(mid,exit)>=0) low=mid;
                else high=mid;
            }
            entry=low;
        }
        for (size_t i=1; i<nodes_.size(); ++i) {
            auto& exit = nodes_[i].rate;
            exit = segments[i-1].max_exit(nodes_[i-1].rate,exit);
            if (exit<0) throw std::runtime_error("infeasible replay braking profile");
        }
        for (auto& node : nodes_) node.rate = std::sqrt(node.rate);
        for (size_t i=1; i<nodes_.size(); ++i) {
            const auto& prev = nodes_[i-1];
            auto& node = nodes_[i];
            node.elapsed = prev.elapsed + 2*(node.source-prev.source)/(prev.rate+node.rate);
            if (!std::isfinite(node.elapsed) || node.elapsed <= prev.elapsed)
                throw std::runtime_error("unrepresentable recording path duration");
        }
    }

    static constexpr double planned_fraction = .90;
    static double braking_limit(size_t j) { return j%8 == 3 ? 6.0 : 2.4; }

    // At equal braking capability, compare where the feedback and command
    // would stop. Penalize overrun only in the direction of measured travel.
    static double stopping_lead(size_t j, double q, double dq, double target, double target_dq) {
        if (dq == 0) return 0;
        const double twice_brake = 2*braking_limit(j);
        const double measured_stop = q + dq*std::abs(dq)/twice_brake;
        const double target_stop = target + target_dq*std::abs(target_dq)/twice_brake;
        return std::max(0.0,(dq>0 ? 1 : -1)*(measured_stop-target_stop));
    }

    double duration() const { return recorded_speed_ > 0 ? source_duration_/recorded_speed_ : nodes_.back().elapsed + 2*half_window; }

    TeachingTrajectory::Sample sample(const TeachingTrajectory& path, double elapsed) const {
        if (recorded_speed_ > 0) {
            const auto instant = at(elapsed);
            auto result = path.sample(instant.source);
            result.time = instant.source;
            for (auto& v : result.velocity) v *= instant.rate;
            return result;
        }
        const double middle = elapsed-half_window;
        const auto center = at(middle);
        auto result = path.sample(center.source);
        result.time = center.source;
        for (auto& v : result.velocity) v *= center.rate;
        if (elapsed <= 0 || elapsed >= duration()) return result;
        // Triangular smoothing in planned time, shared by both arms. Averaging
        // bounded positions and derivatives preserves their component limits.
        constexpr int steps = 10;
        constexpr double norm = steps*steps;
        auto q = result.position;
        auto dq = result.velocity;
        auto window_min = q;
        auto window_max = q;
        for (size_t j=0; j<16; ++j) {
            if (j%8==7) continue;
            q[j] /= steps;
            dq[j] /= steps;
        }
        for (int k=1-steps; k<steps; ++k) {
            if (k==0) continue;
            const double weight=(steps-std::abs(k))/norm;
            const auto time = at(middle+k*half_window/steps);
            const auto sample = path.sample(time.source);
            for (size_t j=0; j<16; ++j) {
                if (j%8==7) continue;
                window_min[j] = std::min(window_min[j], sample.position[j]);
                window_max[j] = std::max(window_max[j], sample.position[j]);
                q[j] += weight*sample.position[j];
                dq[j] += weight*sample.velocity[j]*time.rate;
            }
        }
        // A convex average must remain inside its input range, even at a hard stop.
        for (size_t j=0; j<16; ++j) q[j] = std::clamp(q[j], window_min[j], window_max[j]);
        result.position = q;
        result.velocity = dq;
        return result;
    }

    Instant at(double elapsed) const {
        if (recorded_speed_ > 0) {
            if (elapsed >= duration()) return {source_duration_, 0};
            return {std::max(0., elapsed)*recorded_speed_, recorded_speed_};
        }
        if (elapsed <= 0) return {0,nodes_.front().rate};
        if (elapsed >= nodes_.back().elapsed) return {nodes_.back().source,0};
        const auto b = std::upper_bound(nodes_.begin(),nodes_.end(),elapsed,
            [](double t,const Node& n){ return t<n.elapsed; });
        const auto& a = *(b-1);
        const double dt = elapsed-a.elapsed;
        const double rate = a.rate + (b->rate-a.rate)*dt/(b->elapsed-a.elapsed);
        return {a.source+.5*(a.rate+rate)*dt,rate};
    }

private:
    double recorded_speed_, source_duration_;
    static constexpr double half_window = .049;
    struct Node { double source, rate, elapsed; };
    struct BrakeSegment {
        // Each inequality is a*entry_rate_squared+b*exit_rate_squared <= limit.
        struct Bound { double a, b, limit; };
        std::vector<Bound> bounds;
        void add(double a,double b,double limit) { bounds.push_back({a,b,limit}); }
        double max_exit(double entry,double cap) const {
            double low = 0, high = cap;
            for (const auto& bound : bounds) {
                const double remaining = bound.limit-bound.a*entry;
                if (bound.b>0) high=std::min(high,remaining/bound.b);
                else if (bound.b<0) low=std::max(low,remaining/bound.b);
                else if (remaining<0) return -1;
                if (high<low) return -1;
            }
            return high;
        }
    };
    std::vector<Node> nodes_;
};
