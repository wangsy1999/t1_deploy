// Lightweight read-only Booster DDS -> JSON-lines bridge for joint_monitor.py.
// Never publishes LowCmd or calls B1LocoClient.
#include "t1_control_signals.h"
#include "t1_hardware.h"
#include "t1_joint_mapping.h"

#include <booster/idl/b1/LowCmd.h>
#include <booster/idl/b1/LowState.h>
#include <booster/robot/b1/b1_api_const.hpp>
#include <booster/robot/channel/channel_factory.hpp>
#include <booster/robot/channel/channel_subscriber.hpp>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <unistd.h>

namespace {
using Clock = std::chrono::steady_clock;
using booster_interface::msg::LowCmd;
using booster_interface::msg::LowState;
constexpr std::size_t kJoints = t1_joints::kJointCount;

bool AllFinite(const float* values, std::size_t count) {
    for (std::size_t i = 0; i < count; ++i) {
        if (!std::isfinite(values[i])) return false;
    }
    return true;
}

class JsonEmitter {
public:
    explicit JsonEmitter(FILE* out) : out_(out) {}

    bool Emit(const std::string& line) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!out_ || broken_) return false;
        if (std::fwrite(line.data(), 1, line.size(), out_) != line.size() ||
            std::fputc('\n', out_) == EOF ||
            std::fflush(out_) != 0) {
            broken_ = true;
            t1_control::stop_requested = 1;
            return false;
        }
        return true;
    }

private:
    FILE* out_;
    std::mutex mutex_;
    bool broken_ = false;
};

class RateLimiter {
public:
    explicit RateLimiter(double rate_hz)
        : period_(std::chrono::duration_cast<Clock::duration>(
              std::chrono::duration<double>(1.0 / std::max(1.0, rate_hz)))) {}

    bool Allow() {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = Clock::now();
        if (has_last_ && now - last_ < period_) return false;
        last_ = now;
        has_last_ = true;
        return true;
    }

private:
    Clock::duration period_;
    std::mutex mutex_;
    Clock::time_point last_{};
    bool has_last_ = false;
};

void EmitLowState(const LowState& msg, JsonEmitter& emitter, RateLimiter& limiter) {
    if (!limiter.Allow()) return;
    const auto& motors = t1_hardware::MotorStates(msg);
    if (motors.size() < kJoints) return;
    const auto& imu = msg.imu_state();
    if (!AllFinite(imu.rpy().data(), 3) ||
        !AllFinite(imu.gyro().data(), 3) ||
        !AllFinite(imu.acc().data(), 3)) {
        return;
    }
    for (std::size_t i = 0; i < kJoints; ++i) {
        if (!std::isfinite(motors[i].q()) ||
            !std::isfinite(motors[i].dq()) ||
            !std::isfinite(motors[i].tau_est())) {
            return;
        }
    }

    std::ostringstream os;
    os << std::setprecision(9);
    os << "{\"t\":\"state\",\"imu\":{\"rpy\":["
       << imu.rpy()[0] << ',' << imu.rpy()[1] << ',' << imu.rpy()[2]
       << "],\"gyro\":["
       << imu.gyro()[0] << ',' << imu.gyro()[1] << ',' << imu.gyro()[2]
       << "],\"acc\":["
       << imu.acc()[0] << ',' << imu.acc()[1] << ',' << imu.acc()[2]
       << "]},\"m\":[";
    for (std::size_t i = 0; i < kJoints; ++i) {
        if (i) os << ',';
        os << '[' << motors[i].q() << ',' << motors[i].dq() << ','
           << motors[i].tau_est() << ',' << static_cast<unsigned>(motors[i].temperature()) << ']';
    }
    os << "]}";
    emitter.Emit(os.str());
}

void EmitLowCmd(const char* kind, const LowCmd& msg, JsonEmitter& emitter, RateLimiter& limiter) {
    if (!limiter.Allow()) return;
    const auto& cmds = msg.motor_cmd();
    if (cmds.size() < kJoints) return;
    for (std::size_t i = 0; i < kJoints; ++i) {
        if (!std::isfinite(cmds[i].q()) || !std::isfinite(cmds[i].dq()) ||
            !std::isfinite(cmds[i].kp()) || !std::isfinite(cmds[i].kd()) ||
            !std::isfinite(cmds[i].tau())) {
            return;
        }
    }

    std::ostringstream os;
    os << std::setprecision(9);
    os << "{\"t\":\"" << kind << "\",\"m\":[";
    for (std::size_t i = 0; i < kJoints; ++i) {
        if (i) os << ',';
        os << '[' << cmds[i].q() << ',' << cmds[i].dq() << ','
           << cmds[i].kp() << ',' << cmds[i].kd() << ','
           << cmds[i].tau() << ',' << static_cast<unsigned>(cmds[i].mode()) << ']';
    }
    os << "]}";
    emitter.Emit(os.str());
}

void PrintUsage(const char* program) {
    std::cerr << "Usage: " << program
              << " [--domain N] [--interface IF] [--rate HZ]\n"
              << "Read-only Booster T1 23DOF DDS subscriber streaming JSON lines to stdout.\n";
}
}  // namespace

int main(int argc, char** argv) {
    int domain = 1;
    std::string interface = "lo";
    double rate_hz = 60.0;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            PrintUsage(argv[0]);
            return 0;
        } else if (arg == "--domain" && i + 1 < argc) {
            domain = std::stoi(argv[++i]);
        } else if (arg == "--interface" && i + 1 < argc) {
            interface = argv[++i];
        } else if (arg == "--rate" && i + 1 < argc) {
            rate_hz = std::stod(argv[++i]);
        } else {
            std::cerr << "Unknown or incomplete argument: " << arg << '\n';
            PrintUsage(argv[0]);
            return 2;
        }
    }
    if (domain < 0 || !std::isfinite(rate_hz) || rate_hz <= 0.0) {
        std::cerr << "Invalid domain or rate\n";
        return 2;
    }

    // Reserve original stdout strictly for JSON lines; route Booster SDK logs to stderr.
    const int json_fd = dup(STDOUT_FILENO);
    if (json_fd < 0 || dup2(STDERR_FILENO, STDOUT_FILENO) < 0) {
        std::cerr << "Failed to isolate JSON output stream\n";
        return 1;
    }
    FILE* json_out = fdopen(json_fd, "w");
    if (!json_out) {
        close(json_fd);
        std::cerr << "Failed to open JSON output stream\n";
        return 1;
    }

    t1_control::InstallSignalHandlers();
    JsonEmitter emitter(json_out);
    RateLimiter state_limit(rate_hz);
    RateLimiter cmd_limit(rate_hz);
    RateLimiter target_limit(rate_hz);
    RateLimiter dry_limit(rate_hz);
    RateLimiter enable_limit(rate_hz);

    booster::robot::ChannelFactory::Instance()->Init(domain, interface);

    booster::robot::ChannelSubscriber<LowState> sub_state(
        booster::robot::b1::kTopicLowState,
        [&](const void* msg) {
            if (msg) EmitLowState(*static_cast<const LowState*>(msg), emitter, state_limit);
        });
    booster::robot::ChannelSubscriber<LowCmd> sub_cmd(
        booster::robot::b1::kTopicJointCtrl,
        [&](const void* msg) {
            if (msg) EmitLowCmd("cmd", *static_cast<const LowCmd*>(msg), emitter, cmd_limit);
        });
    booster::robot::ChannelSubscriber<LowCmd> sub_target(
        "rt/t1/reset_target",
        [&](const void* msg) {
            if (msg) EmitLowCmd("target", *static_cast<const LowCmd*>(msg), emitter, target_limit);
        });
    booster::robot::ChannelSubscriber<LowCmd> sub_dry(
        "rt/t1/dry_run_target",
        [&](const void* msg) {
            if (msg) EmitLowCmd("dry_target", *static_cast<const LowCmd*>(msg), emitter, dry_limit);
        });
    booster::robot::ChannelSubscriber<LowCmd> sub_enable(
        "rt/t1/reset_enable",
        [&](const void* msg) {
            if (msg) EmitLowCmd("enable", *static_cast<const LowCmd*>(msg), emitter, enable_limit);
        });

    sub_state.InitChannel();
    sub_cmd.InitChannel();
    sub_target.InitChannel();
    sub_dry.InitChannel();
    sub_enable.InitChannel();

    emitter.Emit("{\"t\":\"ready\"}");

    while (!t1_control::StopRequested()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    sub_state.CloseChannel();
    sub_cmd.CloseChannel();
    sub_target.CloseChannel();
    sub_dry.CloseChannel();
    sub_enable.CloseChannel();
    std::fclose(json_out);
    return 0;
}
