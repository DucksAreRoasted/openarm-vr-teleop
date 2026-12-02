#include <controller/replay_arm.hpp>
#include <hardware/mujoco_teleop_hardware.hpp>
#include <controller/teaching_replay.hpp>
#include <controller/replay_preparation.hpp>
#include <controller/replay_path_clock.hpp>
#include <controller/replay_preparation_job.hpp>
#include <csignal>
#include <poll.h>
#include <filesystem>
#include <iostream>
#include <limits>
#include <unistd.h>

namespace {
volatile std::sig_atomic_t running = 1;
void stop(int) { running = 0; }
using Pose = TeachingTrajectory::Pose;
Pose join(const ReplayArm::Pose& left, const ReplayArm::Pose& right) {
    Pose result{};
    std::copy(left.begin(), left.end(), result.begin());
    std::copy(right.begin(), right.end(), result.begin()+8);
    return result;
}
ReplayArm::Pose half(const Pose& pose, size_t offset) {
    ReplayArm::Pose result{};
    std::copy_n(pose.begin()+offset, 8, result.begin());
    return result;
}
double arm_error(const Pose& a, const Pose& b) {
    double error = 0;
    for (size_t i = 0; i < 16; ++i) if (i%8 != 7) error = std::max(error, std::abs(a[i]-b[i]));
    return error;
}
double pose_gap(const Pose& a, const Pose& b) {
    double gap = 0;
    for (size_t i = 0; i < 16; ++i) gap = std::max(gap, std::abs(a[i]-b[i]));
    return gap;
}

// Only change the next run while holding an endpoint, never mid-motion.
void update_repeat(const std::string& command, bool holding, int& repeat) {
    if (command.rfind("repeat ", 0) != 0) return;
    try {
        const auto value = command.substr(7);
        size_t end = 0;
        const int requested = std::stoi(value, &end);
        if (!holding || end != value.size() || requested < 0 || requested > 10000)
            throw std::invalid_argument("invalid repeat setting or phase");
        repeat = requested;
        std::cout << "[replay] REPEAT_SET loops=" << repeat << std::endl;
    } catch (const std::exception&) {
        std::cout << "[replay] REPEAT_REJECTED: hold first or final frame; expected 0..10000" << std::endl;
    }
}

void finish_loop(const std::string& command, bool playing, int cycle, int& repeat) {
    if (command != "finish_loop") return;
    if (playing) {
        repeat = cycle;
        std::cout << "[replay] LOOP_END_REQUESTED loop=" << cycle
                  << ": finish current cycle and hold final pose" << std::endl;
    } else {
        std::cout << "[replay] LOOP_END_REJECTED: playback has not started" << std::endl;
    }
}

// Data preview restores recorded joint states. It never constructs a CAN arm or
// passes through the real-arm servo's velocity limits and catch-up pauses.
void preview(const TeachingTrajectory& trajectory, const std::string& xml,
             double speed, int repeat, bool wait_for_start, const std::string& startup_file, double transition_sec, double hold_sec) {
    if (xml.empty()) throw std::runtime_error("simulation requires --xml");
    auto world = std::make_shared<MujocoSimWorld>(xml, "OpenArm trajectory preview");
    MujocoTeleopHardware left(world, "left"), right(world, "right");
    Pose initial{};
    initial[3] = initial[11] = 1.570796;
    left.set_home(std::vector<double>(initial.begin(), initial.begin()+7), initial[7]);
    right.set_home(std::vector<double>(initial.begin()+8, initial.begin()+15), initial[15]);
    const auto first = trajectory.sample(0);
    ReplayPreparation preparation(startup_file, transition_sec, hold_sec);
    preparation.reset(initial, first.position, true);
    // Manual start parks on the startup pose. The recording's own first frame
    // is often not a left/right mirror, so connecting to it is part of playback.
    bool park_at_startup = wait_for_start && preparation.startup_duration() > 1e-9;
    bool holding_startup = false;
    double alignment_duration = park_at_startup ? preparation.startup_duration() : preparation.duration();
    using Clock = std::chrono::steady_clock;
    auto anchor = Clock::now(), next_log = anchor;
    double offset = 0;
    int cycle = 1;
    bool paused = false, complete = false, aligning = alignment_duration > 1e-6;
    bool wait_at_start = wait_for_start, ready = wait_at_start && !aligning;
    std::string input;
    if (aligning) {
        std::cout << "[replay] ALIGNING mode=preview transition_seconds=" << alignment_duration << std::endl;
    } else if (ready) {
        std::cout << "[replay] READY: holding first frame; waiting for play" << std::endl;
    } else {
        std::cout << "[replay] PLAYING mode=preview speed=" << speed << std::endl;
    }
    while (running) {
        const auto now = Clock::now();
        bool finished_now = false;
        double position = offset + (paused || complete || ready ? 0 :
            std::chrono::duration<double>(now-anchor).count()*(aligning ? 1 : speed));
        pollfd commands{STDIN_FILENO, POLLIN, 0};
        if (poll(&commands, 1, 0) > 0 && (commands.revents & POLLIN)) {
            char buffer[256];
            const ssize_t count = read(STDIN_FILENO, buffer, sizeof(buffer));
            if (count > 0) input.append(buffer, static_cast<size_t>(count));
            for (size_t end; (end = input.find('\n')) != std::string::npos;) {
                const auto command = input.substr(0, end); input.erase(0, end+1);
                update_repeat(command, complete || ready, repeat);
                finish_loop(command, !complete && !ready && !wait_at_start, cycle, repeat);
                if (command == "pause" && !paused && !ready) { offset = position; paused = true; }
                if (command == "resume" && paused && !ready) { anchor = now; paused = false; }
                if (command == "play" && ready) {
                    ready = false; wait_at_start = false; paused = false;
                    if (holding_startup) {
                        const auto parked = preparation.sample(preparation.startup_duration()).position;
                        holding_startup = false;
                        if (pose_gap(parked, first.position) > 1e-3) {
                            preparation.reset(parked, first.position, true, false);
                            alignment_duration = preparation.duration();
                            position = offset = 0; anchor = now; next_log = now;
                            aligning = alignment_duration > 1e-6;
                            if (aligning) {
                                std::cout << "[replay] ALIGNING mode=preview from startup pose transition_seconds="
                                          << alignment_duration << std::endl;
                                continue;
                            }
                        }
                    }
                    position = offset = 0; anchor = now; next_log = now;
                    std::cout << "[replay] PLAYING mode=preview loop=1 speed=" << speed << std::endl;
                }
                if (command == "prepare" && complete) {
                    holding_startup = false;
                    park_at_startup = false;
                    initial = trajectory.sample(trajectory.duration()).position;
                    preparation.reset(initial, first.position, true, false);
                    alignment_duration = preparation.duration();
                    position = offset = 0; anchor = now; next_log = now;
                    cycle = 1; paused = false; complete = false;
                    wait_at_start = true; aligning = alignment_duration > 1e-6; ready = !aligning;
                    if (aligning) {
                        std::cout << "[replay] ALIGNING mode=preview cycle=1 transition_seconds="
                                  << alignment_duration << std::endl;
                    } else {
                        std::cout << "[replay] READY: holding first frame; waiting for play" << std::endl;
                    }
                }
                if (command == "restart" && complete && !wait_for_start) {
                    position = offset = 0;
                    anchor = now; next_log = now;
                    cycle = 1; paused = false; complete = false;
                    std::cout << "[replay] PLAYING mode=preview loop=1 restart=1 speed=" << speed << std::endl;
                }
                if (command.rfind("seek ", 0) == 0) {
                    if (aligning || ready) {
                        std::cout << "[replay] SEEK_REJECTED: " << (aligning ? "aligning to first frame" : "waiting for play") << std::endl;
                        continue;
                    }
                    try {
                        const auto value = command.substr(5);
                        size_t end = 0;
                        const double requested = std::stod(value, &end);
                        if (end != value.size() || !std::isfinite(requested)) {
                            throw std::invalid_argument("invalid seek time");
                        }
                        position = offset = std::clamp(requested, 0.0, trajectory.duration());
                        anchor = now;
                        // After completion, scrubbing opens a paused preview.
                        if (complete && position < trajectory.duration()) {
                            complete = false; paused = true;
                        }
                        next_log = now;
                        std::cout << "[replay] SEEKED time=" << position << std::endl;
                    } catch (const std::exception&) {
                        std::cout << "[replay] SEEK_REJECTED: expected finite seconds" << std::endl;
                    }
                }
                if (command == "stop") running = 0;
            }
        }
        if (!running) break;
        if (aligning && !paused && position >= alignment_duration) {
            aligning = false;
            position = offset = 0; anchor = now; next_log = now;
            ready = wait_at_start;
            if (ready && park_at_startup) holding_startup = true;
            park_at_startup = false;
            if (ready) std::cout << "[replay] READY: holding first frame; waiting for play" << std::endl;
            else std::cout << "[replay] PLAYING mode=preview speed=" << speed << std::endl;
        }
        const double duration = trajectory.duration();
        if (!aligning && !complete && !ready && position >= duration) {
            // Preserve overshoot across loops, including when rendering stalls.
            const double crossed = std::floor(position/duration);
            if (repeat != 0 && crossed >= repeat-cycle+1) {
                cycle = repeat; position = offset = duration; complete = true;
                finished_now = true;
                std::cout << "[replay] COMPLETE: holding final pose" << std::endl;
            } else {
                if (crossed > std::numeric_limits<int>::max()-cycle) {
                    throw std::runtime_error("preview loop count overflow");
                }
                cycle += static_cast<int>(crossed);
                position = offset = std::fmod(position, duration); anchor = now;
                std::cout << "[replay] PLAYING loop=" << cycle << std::endl;
            }
        }
        auto goal = trajectory.sample(aligning ? 0 : position);
        if (aligning) goal = preparation.sample(std::min(position, preparation.duration()));
        else if (ready && holding_startup) goal = preparation.sample(preparation.startup_duration());
        auto restore = [&](MujocoTeleopHardware& arm, size_t start) {
            std::vector<openarm::damiao_motor::MITParam> commands;
            for (size_t i = start; i < start+7; ++i) {
                commands.push_back({1, 0, goal.position[i],
                    paused || complete || ready ? 0 : goal.velocity[i]*(aligning ? 1 : speed), 0});
            }
            arm.send_arm(commands);
            arm.send_gripper({{1, 0, goal.position[start+7], 0, 0}});
        };
        restore(left, 0); restore(right, 8);
        if (now >= next_log || finished_now) {
            std::cout << "[replay] PROGRESS time=" << (aligning ? 0 : position) << " duration=" << duration
                      << " phase=" << (complete ? "complete" : ready ? "ready" : paused ? "paused" : aligning ? (startup_file.empty() ? "aligning" : preparation.phase(position)) : "playing")
                      << " loop=" << cycle << " loops=" << (repeat == 0 ? "inf" : std::to_string(repeat))
                      << " preparation_time=" << (aligning ? position : alignment_duration)
                      << " startup_duration=" << preparation.startup_duration()
                      << " preparation_duration=" << preparation.duration()
                      << " q0=" << goal.position[0]
                      << " mode=preview" << std::endl;
            next_log = now+std::chrono::milliseconds(500);
        }
        world->forward_and_render();
        if (world->window_should_close()) break;
        // A late render skips display samples; it does not accumulate servo debt.
        std::this_thread::sleep_until(now+std::chrono::milliseconds(5));
    }
    std::cout << "[replay] STOPPED: preview closed" << std::endl;
}
}

int main(int argc, char** argv) {
    try {
        bool simulation = true, source_meters = false, check_only = false, wait_for_start = false;
        bool recorded_timing = false;
        std::array<GripperEvents::Initial,2> initial_grip{};
        double speed = 1.0;
        double transition_sec = openarm::scurve::env_double("OPENARM_QUEST_STARTUP_TRANSITION_SEC", 5, 0, 10);
        double hold_sec = openarm::scurve::env_double("OPENARM_QUEST_STARTUP_HOLD_SEC", .6, 0, 5);
        int repeat = 1, cycle = 1;
        std::string startup_file;
        std::string csv, urdf = "assets/v1.urdf", xml;
        const char* gravity_env = std::getenv("OPENARM_GRAVITY_YAML");
        std::string yaml = gravity_env && *gravity_env ? gravity_env : "config/gravity_comp.yaml";
        std::string left_can = "can1", right_can = "can0";
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            auto value = [&]() { if (++i >= argc) throw std::runtime_error("missing " + arg + " value"); return std::string(argv[i]); };
            if (arg == "--csv") csv = value();
            else if (arg == "--startup-file") startup_file = value();
            else if (arg == "--startup-transition-sec") transition_sec = std::stod(value());
            else if (arg == "--urdf") urdf = value();
            else if (arg == "--xml") xml = value();
            else if (arg == "--gravity-yaml") yaml = value();
            else if (arg == "--left-can") left_can = value();
            else if (arg == "--right-can") right_can = value();
            else if (arg == "--speed") speed = std::stod(value());
            else if (arg == "--repeat") {
                const auto text = value();
                size_t end = 0;
                repeat = std::stoi(text, &end);
                if (end != text.size() || repeat < 0) throw std::runtime_error("repeat must be a nonnegative integer");
            }
            else if (arg == "--gripper-events") continue;  // Older launchers explicitly requested the default.
            else if (arg == "--left-initial" || arg == "--right-initial") {
                const auto state = value();
                auto& initial = initial_grip[arg == "--right-initial"];
                if (state == "open") initial = GripperEvents::Initial::Open;
                else if (state == "grip") initial = GripperEvents::Initial::Grip;
                else if (state != "auto") throw std::runtime_error("invalid initial gripper state");
            }
            else if (arg == "--recorded-timing") recorded_timing = true;
            else if (arg == "--source-meters") source_meters = true;
            else if (arg == "--sim") simulation = true;
            else if (arg == "--real") simulation = false;
            else if (arg == "--check") check_only = true;
            else if (arg == "--wait-for-start") wait_for_start = true;
            else throw std::runtime_error("unknown replay option: " + arg);
        }
        if (csv.empty() || !std::isfinite(speed) || speed < .1 || speed > 1) {
            throw std::runtime_error("--csv is required; speed must be 0.1..1.0");
        }
        if (!simulation && (left_can.empty() || right_can.empty() || left_can == right_can)) {
            throw std::runtime_error("two distinct CAN interfaces are required");
        }
        if (!simulation) {
            std::cout << "[replay] RECORDING_SPEED_LIMITS rad_per_sec J1-J2="
                      << replay_recording_speed_limit(0) << " J3-J4=" << replay_recording_speed_limit(2)
                      << " J5-J7=" << replay_recording_speed_limit(4)
                      << " (command and measured speed, " << kReplayRatedSpeedPercent << "% of 24V rated speed)" << std::endl;
            std::cout << "[replay] PREPARATION_HOLD_STOP_LIMITS rad_per_sec J1-J6="
                      << kReplayArmFeedbackSpeedStop << " J7=" << kReplayWristFeedbackSpeedStop
                      << " gripper=" << kReplayGripperFeedbackSpeedStop
                      << " (absolute measured speed; exceeding limit stops both arms)" << std::endl;
        }
        if (!std::isfinite(transition_sec) || transition_sec < 0 || transition_sec > 10) {
            throw std::runtime_error("startup transition seconds must be 0..10");
        }
        // Validate the entire input offline, before constructing/enabling hardware.
        TeachingTrajectory trajectory;
        trajectory.load(csv);
        trajectory.use_gripper_events(source_meters, simulation, initial_grip);
        for (size_t side = 0; side < 2; ++side) {
            const auto& jaw = trajectory.gripper_events()[side];
            for (const auto& e : jaw.events) {
                std::cout << "[gripper-event] " << (side ? "右" : "左") << "  "
                          << e.time << " s  " << (jaw.initial_between && &e == &jaw.events.front() ? "保持首帧开度" : e.grip ? "夹持" : "松开") << std::endl;
            }
        }
        Pose lower{}, upper{};
        for (size_t arm = 0; arm < 2; ++arm) {
            const std::string side = arm == 0 ? "left" : "right";
            Dynamics dynamics(urdf, "openarm_body_link0", "openarm_"+side+"_link7");
            std::vector<double> lo, hi;
            if (!dynamics.Init() || !dynamics.GetJointPositionLimits(&lo, &hi) || lo.size() != 7) {
                throw std::runtime_error("cannot read replay URDF limits");
            }
            std::copy(lo.begin(), lo.end(), lower.begin()+arm*8);
            std::copy(hi.begin(), hi.end(), upper.begin()+arm*8);
            lower[arm*8+7] = simulation ? 0 : -.98;
            upper[arm*8+7] = simulation ? .044 : .62;
        }
        const size_t normalized = trajectory.validate_limits(lower, upper);
        if (normalized) {
            std::cout << "[replay] NORMALIZED boundary_values=" << normalized
                      << " tolerance_rad=0.01 (encoder overtravel clamped to URDF bounds)" << std::endl;
        }
        std::cout << "[replay] SPLINE clamped-cubic frames=" << trajectory.size()
                  << " sample_dt=0.005 (knot times kept, end velocity 0)" << std::endl;
        std::cout << "[replay] CHECKED frames=" << trajectory.size() << " duration=" << trajectory.duration()
                  << " speed=" << speed << (simulation ? " (recorded pose preview)" :
                      " (recorded torques ignored; gravity recomputed)") << std::endl;
        TeachingTrajectory startup;
        if (!startup_file.empty()) {
            startup.load(startup_file);
            // The Quest startup CSV uses motor radians, independently of the
            // selected recording's gripper units.
            startup.convert_grippers(false, simulation);
            startup.validate_limits(lower, upper);
            std::cout << "[replay] STARTUP_CHECKED file=" << startup_file
                      << " frames=" << startup.size() << " duration=" << startup.duration() << std::endl;
        }
        TeachingTrajectory recording_path;
        std::optional<ReplayPathClock> path_clock;
        if (!simulation) {
            recording_path = trajectory.timing_path(.0026); // 0.15 degrees at recorded frames
            path_clock.emplace(recording_path, speed, recorded_timing);
            std::cout << (recorded_timing ? "[replay] VR_RECORDED_TIMING" : "[replay] POSITION_PRIORITY") << " source_seconds=" << trajectory.duration()
                      << " path_knots=" << recording_path.size() << " planned_seconds=" << path_clock->duration() << std::endl;
        }
        if (check_only) return 0;
        std::signal(SIGINT, stop);
        std::signal(SIGTERM, stop);
        if (simulation) {
            preview(trajectory, xml, speed, repeat, wait_for_start, startup_file, transition_sec, hold_sec);
            return 0;
        }
        GravityTune lt, rt;
        GravityModel model;
        if (!load_gravity_yaml(yaml, &lt, &rt, &model)) throw std::runtime_error("cannot load gravity configuration");
        setenv("OPENARM_GRAVITY_YAML", yaml.c_str(), 1);
        setenv("OPENARM_DIAGNOSTIC_URDF", urdf.c_str(), 1);
        ReplayPreparationJob preparation_job;
        ReplayArm left("left", left_can, urdf, lt, model);
        if (!running) return 0;
        ReplayArm right("right", right_can, urdf, rt, model);
        if (!running) return 0;
        const Pose first_frame = trajectory.sample(0).position;
        left.enable_neutral();
        if (!running) return 0;
        right.enable_neutral();
        if (!running) return 0;
        ReplayArm::capture_pair(left, right);
        const Pose captured = join(left.pose(), right.pose());
        TeachingReplayReference reference(captured, lower, upper);
        ReplayPreparation preparation(startup_file, transition_sec, hold_sec);
        preparation_job.start([startup_file, transition_sec, hold_sec, captured, first_frame]() {
            ReplayPreparation result(startup_file, transition_sec, hold_sec);
            result.reset(captured, first_frame, false);
            return result;
        });
        bool taking_over = true;
        double takeover_time = 0, stable_time = 0;
        double preparation_time = 0;
        bool preparing = false;
        bool aligning = true, paused = false, complete = false;
        bool wait_at_start = wait_for_start, ready = false;
        // Park on the startup end while waiting for play. That pose is the
        // mirrored rest. The recording first frame is reached after play.
        bool release_at_startup = false;
        bool hold_startup_ready = false;
        Pose startup_hold{};
        double path_elapsed = 0, tracking_scale = 0;
        double position = 0, phase_time = 0, settled = 0;
        auto previous = std::chrono::steady_clock::now()-std::chrono::milliseconds(5);
        auto next = std::chrono::steady_clock::now(), next_log = next;
        std::string input;
        std::cout << "[replay] ALIGNING: holding fresh dual-arm pose; ramping stiffness" << std::endl;
        while (running) {
            const auto now = std::chrono::steady_clock::now();
            const double dt = std::chrono::duration<double>(now-previous).count();
            previous = now;
            // Poll without changing inherited terminal flags used by the shell.
            pollfd commands{STDIN_FILENO, POLLIN, 0};
            if (poll(&commands, 1, 0) > 0 && (commands.revents & POLLIN)) {
                char buffer[256];
                const ssize_t count = read(STDIN_FILENO, buffer, sizeof(buffer));
                if (count > 0) input.append(buffer, static_cast<size_t>(count));
                for (size_t end; (end = input.find('\n')) != std::string::npos;) {
                    const auto command = input.substr(0, end); input.erase(0, end+1);
                    update_repeat(command, complete || ready, repeat);
                    finish_loop(command, !complete && !ready && !wait_at_start, cycle, repeat);
                    if (command == "pause" && !ready) paused = true;
                    if (command == "resume" && !ready) paused = false;
                    if (command == "play" && ready) {
                        ready = false; wait_at_start = false; paused = false;
                        phase_time = 0; next_log = now;
                        const auto target = trajectory.sample(0).position;
                        if (hold_startup_ready && pose_gap(startup_hold, target) > 1e-3) {
                            preparation.reset(startup_hold, target, false, false);
                            hold_startup_ready = false;
                            release_at_startup = false;
                            preparing = true;
                            aligning = true;
                            preparation_time = 0;
                            std::cout << "[replay] ALIGNING: from startup pose to recording first frame transition_seconds="
                                      << preparation.duration() << std::endl;
                        } else {
                            hold_startup_ready = false;
                            preparing = false;
                            aligning = false;
                            position = 0;
                            std::cout << "[replay] PLAYING" << std::endl;
                        }
                    }
                    if ((command == "prepare" || (command == "restart" && !wait_for_start)) && complete) {
                        position = 0; phase_time = 0; settled = 0;
                        cycle = 1; paused = false; complete = false; aligning = true;
                        ready = false; wait_at_start = command == "prepare";
                        hold_startup_ready = false;
                        release_at_startup = false;
                        const Pose held = reference.position();
                        const Pose target = trajectory.sample(0).position;
                        preparation_job.start([startup_file, transition_sec, hold_sec, held, target]() {
                            ReplayPreparation result(startup_file, transition_sec, hold_sec);
                            result.reset(held, target, false, false);
                            return result;
                        });
                        preparation_time = 0;
                        preparing = false;
                        next_log = now;
                        std::cout << "[replay] ALIGNING: cycle=1 restart=1 preparing return; holding final pose" << std::endl;
                    }
                    if (command == "stop") running = 0;
                }
            }
            if (!running) break;
            if (taking_over) {
                if (!std::isfinite(dt) || dt <= 0 || dt > .05)
                    throw std::runtime_error("replay: takeover servo deadline missed");
                left.read(); right.read();
                takeover_time += dt;
                left.hold_takeover(half(captured,0), takeover_time);
                right.hold_takeover(half(captured,8), takeover_time);
                const double error = arm_error(captured, join(left.pose(),right.pose()));
                const double velocity = arm_error(Pose{}, join(left.velocity(),right.velocity()));
                stable_time = takeover_time >= .5 && error <= .03 && velocity <= .12
                    ? stable_time + dt : 0;
                if (takeover_time > 4 && stable_time < .10)
                    throw std::runtime_error("replay: takeover did not settle; error_rad=" +
                        std::to_string(error) + " speed_rad_s=" + std::to_string(velocity));
                if (stable_time >= .10 && preparation_job.take(&preparation)) {
                    taking_over = false;
                    preparing = !startup_file.empty();
                    release_at_startup = wait_at_start && preparing && preparation.startup_duration() > 1e-9;
                    std::cout << "[replay] TAKEOVER_SETTLED elapsed=" << takeover_time
                              << " error_rad=" << error << " speed_rad_s=" << velocity << std::endl;
                }
                next += std::chrono::milliseconds(5);
                std::this_thread::sleep_until(next);
                continue;
            }
            if (preparation_job.take(&preparation)) {
                preparing = true;
                preparation_time = phase_time = 0;
                next_log = now;
                std::cout << "[replay] ALIGNING: return trajectory ready; moving to first frame" << std::endl;
            }
            // Keep playback limits active while braking a paused recording.
            const bool playing_recording = !aligning && !ready && !complete;
            right.update_playback_gains(playing_recording, dt);
            left.read(playing_recording);
            right.read(playing_recording);
            auto goal = preparing ? preparation.sample(preparation_time) : trajectory.sample(position);
            if (preparation_job.busy()) {
                goal.position = reference.position();
                goal.velocity.fill(0);
            }
            const bool timed_startup = preparing && preparation.startup_active(preparation_time);
            const double lag = preparing && !timed_startup ? arm_error(goal.position, reference.position()) : 0.0;
            const double rate = lag <= 0.03 ? 1.0 : std::clamp(0.03 / lag, 0.2, 1.0);
            const auto measured = join(left.pose(), right.pose());
            if (!playing_recording) {
                path_elapsed = 0;
                tracking_scale = 1;
            } else {
                // Pace both arms and event times from the worst arm tracking error.
                double error = arm_error(reference.position(), measured);
                const auto measured_speed = join(left.velocity(),right.velocity());
                for (size_t j=0; j<16; ++j) {
                    if (j%8==7) continue;
                    error = std::max(error,ReplayPathClock::stopping_lead(j,measured[j],measured_speed[j],
                                                                         reference.position()[j],reference.velocity()[j]));
                }
                const double wanted = paused ? 0.0 : recorded_timing ? 1.0 : std::clamp((.08-error)/.05, 0.0, 1.0);
                const double previous_scale = tracking_scale;
                // Ramp the dimensionless clock multiplier when pausing or catching up.
                double brake_slew = 2.0;
                if (wanted < previous_scale) {
                    const auto nominal = path_clock->sample(recording_path,path_elapsed);
                    const auto ahead = path_clock->sample(recording_path,path_elapsed+dt);
                    for (size_t j=0; j<16; ++j) {
                        if (j%8==7) continue;
                        const double speed = std::max(std::abs(nominal.velocity[j]),std::abs(ahead.velocity[j]));
                        const double reserve = 1-ReplayPathClock::planned_fraction*previous_scale*previous_scale;
                        if (speed>0) brake_slew=std::min(brake_slew, reserve*ReplayPathClock::braking_limit(j)/speed);
                    }
                }
                tracking_scale += std::clamp(wanted-tracking_scale, -brake_slew*dt, 2.0*dt);
                path_elapsed = std::min(path_clock->duration(), path_elapsed + .5*(previous_scale+tracking_scale)*dt);
                goal = path_clock->sample(recording_path,path_elapsed);
                position = goal.time;
                for (auto& v : goal.velocity) v *= tracking_scale;
            }
            if (!playing_recording) {
                for (auto& v : goal.velocity) v *= (!paused && preparing) ? rate : 0.0;
            }
            if (ready && hold_startup_ready) {
                goal.position = startup_hold;
                goal.velocity.fill(0);
            }
            if (paused && !playing_recording) {
                goal.position = reference.position();
                goal.velocity.fill(0);
            }
            if ((timed_startup && !paused) || playing_recording) {
                reference.follow_path(goal, measured, join(left.velocity(), right.velocity()), dt);
            } else {
                reference.step(goal, measured, join(left.velocity(), right.velocity()), dt,
                               aligning && !preparing);
            }
            const int diagnostic_phase = (aligning || preparing) ? 1 : (paused || ready || complete) ? 3 : 2;
            const auto diagnostic_source = playing_recording ? trajectory.sample(position).position : goal.position;
            left.set_diagnostic_context(half(diagnostic_source, 0), diagnostic_phase, position);
            right.set_diagnostic_context(half(diagnostic_source, 8), diagnostic_phase, position);
            left.send(half(reference.position(), 0), half(reference.velocity(), 0));
            right.send(half(reference.position(), 8), half(reference.velocity(), 8));
            if (!paused) phase_time += dt;
            if (aligning && !paused && !preparation_job.busy()) {
                if (phase_time > 120 + (preparing ? preparation.duration()*10 : 0)) {
                    throw std::runtime_error("alignment timed out");
                }
                // The shared startup uses wall time, as in Quest. Only the
                // separate connection to the recording waits for catch-up.
                const double prep_limit = release_at_startup ? preparation.startup_duration() : preparation.duration();
                if (preparing && arm_error(goal.position, measured) < .12) {
                    const double prep_rate = timed_startup ? 1.0 : rate;
                    preparation_time = std::min(prep_limit, preparation_time + dt * prep_rate);
                }
                const Pose settle = (release_at_startup && preparing)
                    ? preparation.sample(prep_limit).position
                    : trajectory.sample(0).position;
                if ((!preparing || preparation_time >= prep_limit) &&
                    arm_error(settle, reference.position()) < .015 &&
                    arm_error(settle, measured) < .12) {
                    if (release_at_startup) {
                        startup_hold = settle;
                        hold_startup_ready = true;
                    }
                    release_at_startup = false;
                    preparing = false;
                    aligning = false; phase_time = 0;
                    ready = wait_at_start;
                    if (ready) std::cout << "[replay] READY: holding first frame; waiting for play" << std::endl;
                    else std::cout << "[replay] PLAYING" << std::endl;
                }
            } else if (!aligning && !paused && !complete && !ready) {
                if (path_elapsed >= path_clock->duration()) {
                    const bool at_end = arm_error(goal.position, reference.position()) < .015 && arm_error(goal.position, measured) < .03 &&
                                        arm_error(Pose{},join(left.velocity(),right.velocity())) < .12;
                    settled = at_end ? settled+dt : 0;
                    if (settled > .3) {
                        if (repeat == 0 || cycle < repeat) {
                            ++cycle;
                            position = 0; phase_time = 0; settled = 0;
                            aligning = true;
                            std::cout << "[replay] ALIGNING: cycle=" << cycle
                                      << " slow return to first frame" << std::endl;
                        } else {
                            complete = true;
                            std::cout << "[replay] COMPLETE: holding final pose; Stop releases both arms" << std::endl;
                        }
                    }
                }
            }
            if (now >= next_log) {
                std::cout << "[replay] PROGRESS time=" << position << " duration=" << trajectory.duration()
                          << " phase=" << (complete ? "complete" : ready ? "ready" : paused ? "paused" : preparation_job.busy() ? "preparing" : aligning ? (preparing ? (release_at_startup && preparation_time + 1e-6 >= preparation.startup_duration() ? "startup" : preparation.phase(preparation_time)) : "aligning") : "playing")
                          << " loop=" << cycle << " loops=" << (repeat == 0 ? "inf" : std::to_string(repeat))
                          << " preparation_time=" << preparation_time
                          << " startup_duration=" << preparation.startup_duration()
                          << " preparation_duration=" << preparation.duration()
                          << " left_grip(goal,cmd,q,Nm)=" << goal.position[7] << "," << left.gripper_command() << "," << measured[7] << "," << left.measured[7].effort
                          << " right_grip(goal,cmd,q,Nm)=" << goal.position[15] << "," << right.gripper_command() << "," << measured[15] << "," << right.measured[7].effort
                          << " tracking_scale=" << tracking_scale
                          << " error=" << arm_error(goal.position, measured) << std::endl;
                next_log = now+std::chrono::milliseconds(500);
            }
            next += std::chrono::milliseconds(5);
            std::this_thread::sleep_until(next);
        }
        left.stop(); right.stop();
        std::cout << "[replay] STOPPED: both arms disabled" << std::endl;
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "[replay][ERROR] " << error.what() << std::endl;
        return 1;
    }
}
