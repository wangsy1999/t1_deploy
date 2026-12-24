#pragma once

#include "t1_config_utils.h"
#include "t1_joint_mapping.h"
#include "t1_observation_history.h"
#include "t1_onnx_utils.h"

// Booster T1 velocity locomotion policy interface (supports 21DOF fixed-head or 23DOF policies).
// No Isaac runtime is used. Arrays from DDS are reordered before inference; unmapped DDS joints
// (such as fixed head joints in 21DOF policies) are held at their default DDS positions.
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include <onnxruntime_cxx_api.h>
#include <yaml-cpp/yaml.h>

namespace t1_policy {
constexpr int kJoints = static_cast<int>(t1_joints::kJointCount); // 23 DDS motors
constexpr int kHistory = 5;
using Joints = std::array<float, kJoints>;
using Velocity = std::array<float, 3>; // vx、vy (m/s)、wz (rad/s)
using Frame = std::vector<float>;
using Observation = std::vector<float>;
using Bounds = std::array<float, 2>; // 下限、上限

struct State {
    Joints q{};  // 电机 DDS 顺序的实测关节角度，单位 rad
    Joints dq{}; // 电机 DDS 顺序的实测关节角速度，单位 rad/s
    std::array<float, 4> quaternion{1, 0, 0, 0}; // w,x,y,z
    std::array<float, 3> omega{}; // IMU 测得的机体坐标系角速度，单位 rad/s
};

class Policy {
public:
    explicit Policy(const std::string& config)
        : env_(ORT_LOGGING_LEVEL_WARNING, "t1_locomotion") {
        const auto cfg = YAML::LoadFile(config);
        const auto model_path = t1_config::ResolvePath(config, cfg["policy_path"].as<std::string>());
        LoadJointParameters(cfg);
        LoadActionParameters(cfg);
        LoadObservationParameters(cfg);
        LoadVelocityLimits(cfg);
        LoadNetwork(model_path);
        AllocateBuffers();
        Reset();
    }

    Joints Step(const State& state, const Velocity& velocity) {
        BuildObservationFrame(state, velocity, current_frame_);
        UpdateHistory(current_frame_);
        PackObservationHistory(observation_);
        PredictActions(observation_, action_output_);
        return ProcessActions(action_output_);
    }

    Observation Observe(const State& state, const Velocity& velocity) {
        BuildObservationFrame(state, velocity, current_frame_);
        UpdateHistory(current_frame_);
        PackObservationHistory(observation_);
        return observation_;
    }

    Joints ProcessActions(const std::vector<float>& actions) {
        if (static_cast<int>(actions.size()) != policy_joints_) {
            throw std::runtime_error("Unexpected policy action length");
        }
        Joints target = default_dds_;
        for (int joint = 0; joint < policy_joints_; ++joint) {
            if (!std::isfinite(actions[joint])) {
                throw std::runtime_error("Non-finite policy action");
            }
            const float applied = std::clamp(actions[joint], -raw_clip_, raw_clip_);
            last_action_[joint] = clip_action_feedback_ ? applied : actions[joint];

            const int motor = motor_ids_[joint];
            const float position = action_offset_[joint] + action_scale_[joint] * applied;
            if (!std::isfinite(position)) {
                throw std::runtime_error("Non-finite policy target");
            }
            target[motor] = std::clamp(position, target_clip_[joint][0], target_clip_[joint][1]);
        }
        return target;
    }

    void Reset() {
        std::fill(last_action_.begin(), last_action_.end(), 0.0f);
        history_ready_ = false;
    }

    const char* Interface() const {
        return interface_desc_.c_str();
    }

    Joints DefaultDds() const {
        return default_dds_;
    }

    void ClampVelocity(Velocity& command) const {
        for (int axis = 0; axis < 3; ++axis) {
            command[axis] = std::clamp(command[axis], velocity_limits_[axis][0], velocity_limits_[axis][1]);
        }
    }

    Velocity GamepadVelocity(const Velocity& normalized) const {
        Velocity velocity{};
        for (int axis = 0; axis < 3; ++axis) {
            if (!std::isfinite(normalized[axis])) {
                throw std::runtime_error("Invalid gamepad velocity");
            }
            const float input = std::clamp(normalized[axis], -1.f, 1.f);
            const float speed_limit = input < 0 ? -velocity_limits_[axis][0] : velocity_limits_[axis][1];
            velocity[axis] = input * speed_limit;
        }
        return velocity;
    }

    Joints kp{}, kd{};
    double dt = 0.02;

private:
    static constexpr int kAngularVelocityOffset = 0;
    static constexpr int kGravityOffset = 3;
    static constexpr int kCommandOffset = 6;
    static constexpr int kJointPositionOffset = 9;

    void BuildObservationFrame(const State& state, const Velocity& velocity, Frame& frame) const {
        float norm = 0;
        for (float component : state.quaternion) {
            norm += component * component;
        }
        if (!std::isfinite(norm) || norm < 1e-8f) throw std::runtime_error("Invalid IMU quaternion");
        norm = std::sqrt(norm);
        const float w = state.quaternion[0] / norm;
        const float x = state.quaternion[1] / norm;
        const float y = state.quaternion[2] / norm;
        const float z = state.quaternion[3] / norm;

        for (int i = 0; i < 3; ++i) frame[kAngularVelocityOffset + i] = state.omega[i];
        frame[kGravityOffset] = 2 * (w * y - x * z);
        frame[kGravityOffset + 1] = -2 * (y * z + w * x);
        frame[kGravityOffset + 2] = 2 * (x * x + y * y) - 1;
        for (int i = 0; i < 3; ++i) frame[kCommandOffset + i] = velocity[i];

        const int joint_vel_offset = kJointPositionOffset + policy_joints_;
        const int prev_action_offset = joint_vel_offset + policy_joints_;
        for (int joint = 0; joint < policy_joints_; ++joint) {
            const int motor = motor_ids_[joint];
            frame[kJointPositionOffset + joint] = state.q[motor] - default_pos_[joint];
            frame[joint_vel_offset + joint] = state.dq[motor];
            frame[prev_action_offset + joint] = last_action_[joint];
        }

        for (int i = 0; i < frame_size_; ++i) {
            frame[i] *= obs_scale_[i];
            if (!std::isfinite(frame[i])) throw std::runtime_error("Non-finite observation");
            frame[i] = std::clamp(frame[i], obs_clip_[i][0], obs_clip_[i][1]);
        }
    }

    void UpdateHistory(const Frame& frame) {
        if (!history_ready_) {
            for (auto& slot : history_) {
                std::copy(frame.begin(), frame.end(), slot.begin());
            }
            history_ready_ = true;
        } else {
            for (int i = 0; i + 1 < kHistory; ++i) {
                std::copy(history_[i + 1].begin(), history_[i + 1].end(), history_[i].begin());
            }
            std::copy(frame.begin(), frame.end(), history_.back().begin());
        }
    }

    void PackObservationHistory(Observation& observation) const {
        if (time_major_history_) {
            auto output = observation.begin();
            for (const auto& frame : history_)
                output = std::copy(frame.begin(), frame.end(), output);
        } else {
            const std::array<int, 6> sizes{3, 3, 3, policy_joints_, policy_joints_, policy_joints_};
            t1_inference::PackTermMajor(history_, sizes, observation.begin());
        }
    }

    void PredictActions(Observation& observation, std::vector<float>& actions) {
        std::vector<t1_onnx::InputTensor> inputs;
        inputs.reserve(input_names_.size());
        for (std::size_t i = 0; i < input_names_.size(); ++i) {
            float* data = input_sizes_[i] == frame_size_ ? current_frame_.data() : observation.data();
            inputs.push_back({input_names_[i].c_str(), data, static_cast<std::size_t>(input_sizes_[i]),
                              {1, input_sizes_[i]}});
        }
        t1_onnx::RunInto(*session_, inputs, output_name_, actions);
    }

    void LoadJointParameters(const YAML::Node& cfg) {
        motor_ids_ = t1_config::ReadVector<int>(cfg["joint_ids_map"]);
        t1_joints::ValidateMotorSubset(motor_ids_);
        policy_joints_ = static_cast<int>(motor_ids_.size());
        frame_size_ = 9 + 3 * policy_joints_;
        observation_size_ = frame_size_ * kHistory;
        default_pos_ = t1_config::ReadVector<float>(cfg["default_joint_pos"]);
        if (static_cast<int>(default_pos_.size()) != policy_joints_)
            throw std::runtime_error("default_joint_pos length must match joint_ids_map length");
        default_dds_ = t1_joints::ToMotorOrder(default_pos_, motor_ids_);
        kp = t1_config::ReadArray<float, kJoints>(cfg["stiffness"]);
        kd = t1_config::ReadArray<float, kJoints>(cfg["damping"]);
        for (int i = 0; i < kJoints; ++i)
            if (kp[i] < 0 || kd[i] < 0) throw std::runtime_error("Negative PD gains");
        dt = cfg["step_dt"].as<double>();
        if (!std::isfinite(dt) || dt < 0.002) throw std::runtime_error("Invalid policy step_dt");
    }

    void LoadActionParameters(const YAML::Node& cfg) {
        const auto action = cfg["actions"]["JointPositionAction"];
        action_scale_ = t1_config::ReadVector<float>(action["scale"]);
        action_offset_ = t1_config::ReadVector<float>(action["offset"]);
        if (static_cast<int>(action_scale_.size()) != policy_joints_ ||
            static_cast<int>(action_offset_.size()) != policy_joints_)
            throw std::runtime_error("Action scale/offset length must match joint_ids_map length");
        if (!action["joint_ids"].IsNull())
            throw std::runtime_error("This interface requires full-policy-joint actions");
        raw_clip_ = action["raw_clip"].as<float>(std::numeric_limits<float>::max());
        clip_action_feedback_ = action["clip_action_feedback"].as<bool>(false);
        if (!std::isfinite(raw_clip_) || raw_clip_ <= 0)
            throw std::runtime_error("Invalid raw action clip");
        target_clip_.assign(policy_joints_,
                            {-std::numeric_limits<float>::max(), std::numeric_limits<float>::max()});
        if (!action["clip"].IsNull()) {
            if (!action["clip"].IsSequence() || static_cast<int>(action["clip"].size()) != policy_joints_)
                throw std::runtime_error("Expected " + std::to_string(policy_joints_) + " joint target clip bounds");
            for (int i = 0; i < policy_joints_; ++i) {
                target_clip_[i] = t1_config::ReadArray<float, 2>(action["clip"][i]);
                if (target_clip_[i][0] > target_clip_[i][1])
                    throw std::runtime_error("Reversed joint target clip bounds");
            }
        }
    }

    void LoadObservationParameters(const YAML::Node& cfg) {
        const auto order = cfg["history_order"].as<std::string>("term");
        if (order != "time" && order != "term")
            throw std::runtime_error("Expected history_order time or term");
        time_major_history_ = order == "time";
        const auto observations = cfg["observations"];
        const std::array<const char*, 6> names{"base_ang_vel", "projected_gravity",
            "velocity_commands", "joint_pos_rel", "joint_vel_rel", "last_action"};
        const std::array<int, 6> sizes{3, 3, 3, policy_joints_, policy_joints_, policy_joints_};
        if (observations.size() != names.size()) throw std::runtime_error("Unexpected observation terms");
        obs_scale_.assign(frame_size_, 1.0f);
        obs_clip_.assign(frame_size_, {-std::numeric_limits<float>::max(), std::numeric_limits<float>::max()});
        int term = 0, index = 0;
        for (const auto& entry : observations) {
            if (entry.first.as<std::string>() != names[term])
                throw std::runtime_error("Unexpected observation order");
            const auto node = entry.second;
            if (node["history_length"].as<int>() != kHistory ||
                !node["scale"].IsSequence() || node["scale"].size() != std::size_t(sizes[term]))
                throw std::runtime_error("Expected five-frame observations matching policy joint count");
            Bounds clip{-std::numeric_limits<float>::max(), std::numeric_limits<float>::max()};
            if (!node["clip"].IsNull()) clip = t1_config::ReadArray<float, 2>(node["clip"]);
            if (clip[0] > clip[1]) throw std::runtime_error("Reversed observation clip bounds");
            for (int i = 0; i < sizes[term]; ++i) {
                float value = node["scale"][i].as<float>();
                if (!std::isfinite(value)) throw std::runtime_error("Non-finite observation scale");
                obs_clip_[index] = clip;
                obs_scale_[index++] = value;
            }
            ++term;
        }
    }

    void LoadVelocityLimits(const YAML::Node& cfg) {
        const auto ranges = cfg["commands"]["base_velocity"]["ranges"];
        const std::array<const char*, 3> velocity_names{"lin_vel_x", "lin_vel_y", "ang_vel_z"};
        for (int i = 0; i < 3; ++i) {
            velocity_limits_[i] = t1_config::ReadArray<float, 2>(ranges[velocity_names[i]]);
            if (velocity_limits_[i][0] > 0 || velocity_limits_[i][1] < 0)
                throw std::runtime_error("Command limits must include zero");
        }
    }

    void LoadNetwork(const std::string& model_path) {
        auto options = t1_onnx::CpuSessionOptions();
        options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
        session_ = std::make_unique<Ort::Session>(env_, model_path.c_str(), options);
        const auto count = session_->GetInputCount();
        if ((count != 1 && count != 2) || session_->GetOutputCount() != 1)
            throw std::runtime_error("Expected history input, or current observation and history inputs, and one output");
        bool has_frame = false, has_history = false;
        for (std::size_t i = 0; i < count; ++i) {
            const auto shape = t1_onnx::TensorShape(*session_, true, i);
            if (shape.size() != 2 || shape[0] != 1 ||
                (shape[1] != frame_size_ && shape[1] != observation_size_))
                throw std::runtime_error("Expected float32 inputs [1," + std::to_string(frame_size_) +
                                         "] and/or [1," + std::to_string(observation_size_) + "]");
            const bool frame = shape[1] == frame_size_;
            if ((frame && has_frame) || (!frame && has_history))
                throw std::runtime_error("Duplicate policy input shape");
            has_frame = has_frame || frame;
            has_history = has_history || !frame;
            input_sizes_.push_back(shape[1]);
            input_names_.emplace_back(t1_onnx::TensorName(*session_, true, i));
        }
        if (!has_history || (count == 2 && !has_frame))
            throw std::runtime_error("Policy requires a history input");
        if (t1_onnx::TensorShape(*session_, false, 0) != std::vector<int64_t>({1, policy_joints_}))
            throw std::runtime_error("Expected float32 output [1," + std::to_string(policy_joints_) + "]");
        output_name_ = t1_onnx::TensorName(*session_, false, 0);
        interface_desc_ = count == 2
            ? "float32 [1," + std::to_string(frame_size_) + "] + [1," + std::to_string(observation_size_) +
              "] -> [1," + std::to_string(policy_joints_) + "]"
            : "float32 [1," + std::to_string(observation_size_) + "] -> [1," +
              std::to_string(policy_joints_) + "]";
    }

    void AllocateBuffers() {
        current_frame_.assign(frame_size_, 0.0f);
        for (auto& slot : history_) slot.assign(frame_size_, 0.0f);
        observation_.assign(observation_size_, 0.0f);
        action_output_.assign(policy_joints_, 0.0f);
        last_action_.assign(policy_joints_, 0.0f);
    }

    Ort::Env env_;
    std::unique_ptr<Ort::Session> session_;
    std::vector<std::string> input_names_;
    std::vector<int64_t> input_sizes_;
    std::string output_name_;
    std::string interface_desc_;

    int policy_joints_ = 0;
    int frame_size_ = 0;
    int observation_size_ = 0;

    std::vector<int> motor_ids_;
    std::vector<float> default_pos_;
    Joints default_dds_{};
    std::vector<float> action_scale_;
    std::vector<float> action_offset_;
    std::vector<Bounds> target_clip_;
    float raw_clip_ = std::numeric_limits<float>::max();
    bool clip_action_feedback_ = false;

    Frame obs_scale_;
    std::vector<Bounds> obs_clip_;
    std::array<Bounds, 3> velocity_limits_{};
    bool time_major_history_ = false;

    Frame current_frame_;
    std::array<Frame, kHistory> history_;
    Observation observation_;
    std::vector<float> action_output_;
    std::vector<float> last_action_;
    bool history_ready_ = false;
};
}  // namespace t1_policy
