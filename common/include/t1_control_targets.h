#pragma once

#include "t1_hardware.h"
#include "t1_joint_mapping.h"
#include <algorithm>
#include <array>
#include <cmath>

namespace t1_control {
// Callers validate the positive reset duration when parsing their own options.
inline double ResetProgress(double elapsed_seconds, double duration_seconds) {
    return std::clamp(elapsed_seconds / duration_seconds, 0.0, 1.0);
}
inline float InterpolateReset(float start, float target, double progress) {
    if (progress <= 0) return start;
    if (progress >= 1) return target;
    const double blend = progress * progress * (3.0 - 2.0 * progress);
    return static_cast<float>(start + blend * (target - start));
}

template<class State>
std::array<float, t1_joints::kJointCount> JointPositions(const State& state) {
    const auto& motors = t1_hardware::MotorStates(state);
    std::array<float, t1_joints::kJointCount> positions{};
    for (std::size_t joint = 0; joint < t1_joints::kJointCount; ++joint)
        positions[joint] = motors[joint].q();
    return positions;
}

template<std::size_t N>
bool NearPose(const std::array<float, N>& measured, const std::array<float, N>& expected, float tolerance = .35f) {
    for (std::size_t joint = 0; joint < N; ++joint)
        if (std::abs(measured[joint] - expected[joint]) > tolerance) return false;
    return true;
}

template<class Input>
bool InputReady(const Input* input) {
    return !input || (input->Ready() && input->Centered() &&
                      !(input->HoldRequired() && input->MovingEnabled()));
}

inline std::array<float, t1_joints::kJointCount> InterpolateResetPose(
    const std::array<float, t1_joints::kJointCount>& start,
    const std::array<float, t1_joints::kJointCount>& target, double progress) {
    std::array<float, t1_joints::kJointCount> positions{};
    for (std::size_t joint = 0; joint < t1_joints::kJointCount; ++joint)
        positions[joint] = InterpolateReset(start[joint], target[joint], progress);
    return positions;
}

// Positions and PD gains are all in DDS motor order at this boundary.
template<class Command>
void SetPositionTargets(Command& command,
                        const std::array<float, t1_joints::kJointCount>& positions,
                        const std::array<float, t1_joints::kJointCount>& kp,
                        const std::array<float, t1_joints::kJointCount>& kd) {
    t1_hardware::EnsureCommandLayout(command);
    for (std::size_t joint = 0; joint < t1_joints::kJointCount; ++joint) {
        auto& motor = command.motor_cmd()[joint];
        motor.mode(1);
        motor.q(positions[joint]);
        motor.kp(kp[joint]);
        motor.kd(kd[joint]);
        motor.dq(0.0f);
        motor.tau(0.0f);
        motor.weight(1.0f);
    }
}

// Populate all 23 Booster T1 controlled joints with damping targets.
template<class Command>
void SetDampingTargets(Command& command, bool hardware, float stop_kd) {
    t1_hardware::EnsureCommandLayout(command);
    for (std::size_t i = 0; i < t1_joints::kJointCount; ++i) {
        auto& motor = command.motor_cmd()[i];
        motor.mode(hardware ? 1 : 0);
        motor.q(0.0f);
        motor.dq(0.0f);
        motor.kp(0.0f);
        motor.tau(0.0f);
        motor.kd(hardware ? stop_kd : 0.0f);
        motor.weight(hardware ? 1.0f : 0.0f);
    }
}
}  // namespace t1_control
