#pragma once

#include "t1_hardware.h"
#include "t1_joint_mapping.h"
#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <sstream>
#include <string>
#include <unistd.h>
#include <utility>
#include <vector>

namespace t1_dwaq_app {
class DdsMotion {
    using Clock = std::chrono::steady_clock;
    static constexpr std::size_t kJoints = t1_joints::kJointCount;
    using Joints = std::array<float, kJoints>;

public:
    DdsMotion(int request_fd, int reply_fd) : request_fd_(request_fd), reply_fd_(reply_fd) {}

    template<class Log>
    void Select(char key, Log& log) {
        if (names_.empty()) {
            log.Line() << "SuperMimic worker is not ready.\n";
            return;
        }
        const int count = static_cast<int>(names_.size());
        selected_ = (selected_ + (key == ']' ? 1 : -1) + count) % count;
        log.Line() << "SuperMimic selected " << names_[selected_] << '\n';
    }

    template<class Log>
    void Start(Log& log) {
        if (names_.empty()) {
            log.Line() << "SuperMimic worker is not ready.\n";
        } else if (playing_ || pending_ || blend_ > 0) {
            log.Line() << "SuperMimic is playing or returning to DWaQ.\n";
        } else {
            requested_motion_ = selected_;
            playing_ = true;
            next_step_ = Clock::now();
            log.Line() << "SuperMimic started " << names_[selected_] << '\n';
        }
    }

    void Cancel() {
        playing_ = false;
        have_target_ = false;
        blend_ = 0;
    }

    template<class State, class Log>
    void Update(const State& state, Log& log) {
        char buffer[4096];
        const auto size = read(reply_fd_, buffer, sizeof(buffer));
        if (size > 0) {
            reply_.append(buffer, size);
            const auto end = reply_.find('\n');
            if (end != std::string::npos) {
                ProcessReply(reply_.substr(0, end), log);
                reply_.erase(0, end + 1);
            }
        } else if (!dead_ && (size == 0 || (errno != EAGAIN && errno != EINTR))) {
            dead_ = true;
            playing_ = false;
            names_.clear();
            log.Line() << "SuperMimic worker disconnected. Returning to DWaQ.\n";
        }
        const auto now = Clock::now();
        if (playing_ && pending_ && now - request_time_ > (have_target_ ? std::chrono::milliseconds(150) : std::chrono::seconds(2))) {
            playing_ = false;
            log.Line() << "SuperMimic inference timed out. Returning to DWaQ.\n";
        }
        if (playing_ && !pending_ && now >= next_step_) {
            const auto& motors = t1_hardware::MotorStates(state);
            const auto quat = t1_hardware::RpyToQuaternion(state.imu_state().rpy());
            std::ostringstream request;
            request << requested_motion_;
            for (float v : quat) request << ' ' << v;
            for (float v : state.imu_state().gyro()) request << ' ' << v;
            for (std::size_t i = 0; i < kJoints; ++i) request << ' ' << motors[i].q();
            for (std::size_t i = 0; i < kJoints; ++i) request << ' ' << motors[i].dq();
            request << '\n';
            const auto packet = request.str();
            if (write(request_fd_, packet.data(), packet.size()) == static_cast<ssize_t>(packet.size())) {
                pending_ = true;
                requested_motion_ = -1;
                request_time_ = now;
                const auto period = std::chrono::milliseconds(20);
                next_step_ += period;
                if (next_step_ <= now) next_step_ = now + period;
            } else {
                playing_ = false;
                log.Line() << "SuperMimic request failed. Returning to DWaQ.\n";
            }
        }
        const float elapsed = std::chrono::duration<float>(now - last_update_).count();
        last_update_ = now;
        if (have_target_) blend_ = std::clamp(blend_ + elapsed * (playing_ ? 4.f : -4.f), 0.f, 1.f);
        if (!playing_ && blend_ == 0) have_target_ = false;
    }

    template<class Command>
    void Apply(Command& command) const {
        if (blend_ == 0) return;
        for (std::size_t i = 0; i < kJoints; ++i) {
            auto& motor = command.motor_cmd()[i];
            const float base_kp = (1 - blend_) * motor.kp();
            const float motion_kp = blend_ * kp_[i];
            motor.kp(base_kp + motion_kp);
            motor.q((base_kp * motor.q() + motion_kp * target_[i]) / motor.kp());
            motor.kd((1 - blend_) * motor.kd() + blend_ * kd_[i]);
        }
    }

private:
    static bool ReadJoints(std::istringstream& input, Joints& values) {
        for (auto& value : values)
            if (!(input >> value) || !std::isfinite(value)) return false;
        return true;
    }

    template<class Log>
    void ProcessReply(const std::string& reply, Log& log) {
        std::istringstream input(reply);
        std::string kind;
        input >> kind;
        if (kind == "ready") {
            int count;
            if (!(input >> count >> selected_) || count <= 0 || selected_ < 0 || selected_ >= count ||
                !ReadJoints(input, kp_) || !ReadJoints(input, kd_) ||
                !std::all_of(kp_.begin(), kp_.end(), [](float value) { return value > 0; }) ||
                !std::all_of(kd_.begin(), kd_.end(), [](float value) { return value >= 0; })) return;
            std::vector<std::string> names(count);
            for (auto& name : names)
                if (!(input >> name)) return;
            names_ = std::move(names);
            log.Line() << "SuperMimic ready: " << names_[selected_] << ". [ / ] select, F start.\n";
            return;
        }
        pending_ = false;
        if (!playing_) return;
        Joints target{};
        if (kind == "target" && ReadJoints(input, target)) {
            target_ = target;
            have_target_ = true;
        } else {
            std::string message;
            std::getline(input >> std::ws, message);
            playing_ = false;
            log.Line() << "SuperMimic " << (kind == "done" ? message : "invalid response")
                       << ". Returning to DWaQ.\n";
        }
    }

    int request_fd_, reply_fd_;
    bool playing_ = false, pending_ = false, have_target_ = false, dead_ = false;
    int selected_ = 0, requested_motion_ = -1;
    float blend_ = 0;
    Clock::time_point last_update_ = Clock::now(), request_time_{}, next_step_{};
    std::string reply_;
    std::vector<std::string> names_;
    Joints kp_{}, kd_{}, target_{};
};
}  // namespace t1_dwaq_app
