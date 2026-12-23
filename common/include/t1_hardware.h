#pragma once

#include "t1_config_utils.h"
#include "t1_joint_mapping.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>
#include <booster/idl/b1/LowCmd.h>
#include <booster/idl/b1/LowState.h>
#include <booster/idl/b1/RemoteControllerState.h>
#include <booster/robot/b1/b1_api_const.hpp>

namespace t1_hardware {
inline constexpr std::size_t kJointCount = t1_joints::kJointCount;
static_assert(kJointCount == booster::robot::b1::kJointCnt, "T1 joint count mismatch with Booster SDK");

inline const std::string kTopicRemoteControllerState = "rt/remote_controller_state";

inline const std::vector<booster_interface::msg::MotorState>& MotorStates(
    const booster_interface::msg::LowState& state) {
    return !state.motor_state_serial().empty() ? state.motor_state_serial()
                                               : state.motor_state_parallel();
}

inline void EnsureCommandLayout(booster_interface::msg::LowCmd& cmd) {
    cmd.cmd_type(booster_interface::msg::CmdType::SERIAL);
    if (cmd.motor_cmd().size() != kJointCount) {
        cmd.motor_cmd().resize(kJointCount);
    }
}

// Inverse of booster_sdk_bridge.h ZYX Euler extraction: returns [w, x, y, z].
inline std::array<float, 4> RpyToQuaternion(const std::array<float, 3>& rpy) {
    const double cr = std::cos(double(rpy[0]) * 0.5);
    const double sr = std::sin(double(rpy[0]) * 0.5);
    const double cp = std::cos(double(rpy[1]) * 0.5);
    const double sp = std::sin(double(rpy[1]) * 0.5);
    const double cy = std::cos(double(rpy[2]) * 0.5);
    const double sy = std::sin(double(rpy[2]) * 0.5);
    return {
        static_cast<float>(cr * cp * cy + sr * sp * sy),
        static_cast<float>(sr * cp * cy - cr * sp * sy),
        static_cast<float>(cr * sp * cy + sr * cp * sy),
        static_cast<float>(cr * cp * sy - sr * sp * cy),
    };
}

// World gravity (0, 0, -1) expressed in body frame from ZYX roll/pitch/yaw.
inline std::array<float, 3> ProjectedGravityFromRpy(const std::array<float, 3>& rpy) {
    const double r = rpy[0], p = rpy[1];
    return {
        static_cast<float>(std::sin(p)),
        static_cast<float>(-std::sin(r) * std::cos(p)),
        static_cast<float>(-std::cos(r) * std::cos(p)),
    };
}

// Integrity checks for previewing real state, without enforcing actuator readiness.
inline void CheckTelemetryState(const booster_interface::msg::LowState& state) {
    const auto& motors = MotorStates(state);
    if (motors.size() < kJointCount)
        throw std::runtime_error("Booster LowState has fewer than 23 joints");
    for (std::size_t i = 0; i < kJointCount; ++i) {
        const auto& motor = motors[i];
        if (!std::isfinite(motor.q()) || !std::isfinite(motor.dq()) || !std::isfinite(motor.tau_est()))
            throw std::runtime_error("Non-finite motor state");
    }
    for (float v : state.imu_state().rpy())
        if (!std::isfinite(v)) throw std::runtime_error("Invalid hardware IMU rpy");
    for (float v : state.imu_state().gyro())
        if (!std::isfinite(v)) throw std::runtime_error("Invalid hardware gyroscope");
}

// Validate outgoing fields without changing policy/reset targets.
inline void CheckCommand(const booster_interface::msg::LowCmd& cmd) {
    if (cmd.motor_cmd().size() < kJointCount)
        throw std::runtime_error("Booster LowCmd has fewer than 23 joints");
    for (std::size_t i = 0; i < kJointCount; ++i) {
        const auto& motor = cmd.motor_cmd()[i];
        if (!std::isfinite(motor.q()) || !std::isfinite(motor.dq()) ||
            !std::isfinite(motor.kp()) || !std::isfinite(motor.kd()) || !std::isfinite(motor.tau()))
            throw std::runtime_error("Non-finite hardware command at DDS joint " + std::to_string(i));
    }
}

struct Limits {
    std::array<float, kJointCount> lower{}, upper{};
    double timeout_ms = 100, max_tilt = 1.0, damping_seconds = 0.5;
    float temperature = 70, stop_kd = 1;
    bool limit_target_position = false;
    bool tilt_exit_enabled = true;
    double torso_tilt_cos = std::cos(1.0);

    explicit Limits(const YAML::Node& root, const YAML::Node& fall_exit = YAML::Node()) {
        const auto cfg = root["hardware"];
        if (!cfg) throw std::runtime_error("Missing hardware configuration");
        lower = t1_config::ReadArray<float, kJointCount>(cfg["joint_lower"]);
        upper = t1_config::ReadArray<float, kJointCount>(cfg["joint_upper"]);
        limit_target_position = cfg["limit_target_position"] ? cfg["limit_target_position"].as<bool>() : false;
        timeout_ms = cfg["state_timeout_ms"].as<double>();
        max_tilt = cfg["max_tilt_rad"].as<double>();
        if (fall_exit && !fall_exit.IsNull()) {
            tilt_exit_enabled = fall_exit["enabled"].as<bool>(true);
            max_tilt = fall_exit["max_tilt_rad"].as<double>(max_tilt);
            if (!std::isfinite(max_tilt) || max_tilt <= 0 || max_tilt >= 1.57)
                throw std::runtime_error("real_fall_exit.max_tilt_rad must be between 0 and 1.57");
            torso_tilt_cos = std::cos(max_tilt);
        }
        temperature = cfg["max_temperature_c"].as<float>();
        stop_kd = cfg["stop_kd"].as<float>();
        damping_seconds = cfg["damping_seconds"].as<double>();
        for (double v : {timeout_ms, max_tilt, double(temperature), double(stop_kd), damping_seconds})
            if (!std::isfinite(v) || v <= 0) throw std::runtime_error("Invalid hardware protection setting");
        if (timeout_ms > 500 || max_tilt >= 1.57 || damping_seconds > 5)
            throw std::runtime_error("Hardware protection setting outside supported range");
        for (std::size_t i = 0; i < kJointCount; ++i)
            if (lower[i] + 0.02f >= upper[i])
                throw std::runtime_error("Invalid per-joint hardware limits");
    }

    void CheckState(const booster_interface::msg::LowState& state,
                    const booster_interface::msg::RemoteControllerState* remote = nullptr) const {
        CheckTelemetryState(state);
        const auto& motors = MotorStates(state);
        for (std::size_t i = 0; i < kJointCount; ++i) {
            const auto& motor = motors[i];
            if (static_cast<float>(motor.temperature()) >= temperature)
                throw std::runtime_error("Motor overtemperature at DDS joint " + std::to_string(i));
        }
        const auto& rpy = state.imu_state().rpy();
        const double upright = std::cos(double(rpy[0])) * std::cos(double(rpy[1]));
        if (tilt_exit_enabled && upright < std::cos(max_tilt))
            throw std::runtime_error("Hardware tilt limit");
        if (remote && remote->back())
            throw std::runtime_error("Booster remote requested damping stop");
    }

    void CheckTorsoTilt(float gravity_z) const {
        if (tilt_exit_enabled && gravity_z > -torso_tilt_cos)
            throw std::runtime_error("Torso height/tilt protection triggered");
    }

    // Optional position clamp only; no target slew-rate limiting.
    void PrepareCommand(booster_interface::msg::LowCmd& cmd) const {
        CheckCommand(cmd);
        if (limit_target_position) {
            for (std::size_t i = 0; i < kJointCount; ++i)
                cmd.motor_cmd()[i].q() = std::clamp(cmd.motor_cmd()[i].q(), lower[i], upper[i]);
        }
    }
};
}  // namespace t1_hardware
