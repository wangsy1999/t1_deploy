#pragma once

#include <algorithm>
#include <array>
#include <stdexcept>
#include <string>
#include <vector>

namespace t1_joints {
inline constexpr std::size_t kJointCount = 23;

// Booster T1 23DOF DDS / MuJoCo joint order (matches booster::robot::b1::JointIndex
// and booster_mujoco/booster_robots/t1/T1_23dof.xml).
inline const std::array<std::string, kJointCount> kDdsNames{
    "AAHead_yaw", "Head_pitch",
    "Left_Shoulder_Pitch", "Left_Shoulder_Roll", "Left_Elbow_Pitch", "Left_Elbow_Yaw",
    "Right_Shoulder_Pitch", "Right_Shoulder_Roll", "Right_Elbow_Pitch", "Right_Elbow_Yaw",
    "Waist",
    "Left_Hip_Pitch", "Left_Hip_Roll", "Left_Hip_Yaw", "Left_Knee_Pitch",
    "Left_Ankle_Pitch", "Left_Ankle_Roll",
    "Right_Hip_Pitch", "Right_Hip_Roll", "Right_Hip_Yaw", "Right_Knee_Pitch",
    "Right_Ankle_Pitch", "Right_Ankle_Roll"};

template<std::size_t N> void ValidatePermutation(const std::array<int, N>& ids) {
    std::array<bool, N> seen{};
    for (int id : ids) {
        if (id < 0 || id >= static_cast<int>(N) || seen[id])
            throw std::runtime_error("Joint mapping must be a permutation of motor indices");
        seen[id] = true;
    }
}
inline void ValidateMotorSubset(const std::vector<int>& ids) {
    if (ids.empty() || ids.size() > kJointCount)
        throw std::runtime_error("Joint mapping must contain 1 to " + std::to_string(kJointCount) + " motor indices");
    std::array<bool, kJointCount> seen{};
    for (int id : ids) {
        if (id < 0 || id >= static_cast<int>(kJointCount) || seen[id])
            throw std::runtime_error("Joint mapping must contain unique motor indices");
        seen[id] = true;
    }
}
inline std::array<int, kJointCount> FromNames(const std::vector<std::string>& names) {
    if (names.size() != kDdsNames.size())
        throw std::runtime_error("Expected 23 Booster T1 policy joints");
    std::array<int, kJointCount> ids{};
    for (std::size_t i = 0; i < names.size(); ++i) {
        const auto found = std::find(kDdsNames.begin(), kDdsNames.end(), names[i]);
        if (found == kDdsNames.end()) throw std::runtime_error("Unknown T1 joint: " + names[i]);
        ids[i] = static_cast<int>(found - kDdsNames.begin());
    }
    ValidatePermutation(ids);
    return ids;
}
// Mappings are validated once during configuration, not in the control loop.
template<class T, std::size_t N>
std::array<T, N> ToMotorOrder(const std::array<T, N>& values, const std::array<int, N>& ids) {
    std::array<T, N> result{};
    for (std::size_t i = 0; i < N; ++i) result[ids[i]] = values[i];
    return result;
}
template<class T>
std::array<T, kJointCount> ToMotorOrder(const std::vector<T>& values, const std::vector<int>& ids,
                                        std::array<T, kJointCount> defaults = {}) {
    if (values.size() != ids.size())
        throw std::runtime_error("Joint values length must match joint_ids_map length");
    for (std::size_t i = 0; i < ids.size(); ++i) defaults[ids[i]] = values[i];
    return defaults;
}
template<class T, std::size_t N>
std::array<T, N> ToMotorOrder(const std::array<T, N>& values, const std::array<int, N>& ids,
                              const std::array<T, N>& signs) {
    std::array<T, N> result{};
    for (std::size_t i = 0; i < N; ++i) result[ids[i]] = signs[i] * values[i];
    return result;
}
}  // namespace t1_joints
