#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <booster/idl/b1/LowCmd.h>
#include <booster/robot/b1/b1_api_const.hpp>
#include <booster/robot/channel/channel_publisher.hpp>
#include <booster/robot/channel/channel_subscriber.hpp>

namespace t1_control {
using MotorCommand = booster_interface::msg::LowCmd;

namespace detail {
struct RecentCommands {
    static constexpr std::size_t kCapacity = 64;
    mutable std::mutex mutex;
    std::array<uint64_t, kCapacity> hashes{};
    std::size_t next = 0;
    std::size_t count = 0;

    static uint64_t Hash(const MotorCommand& cmd) {
        uint64_t h = 14695981039346656037ULL;
        auto mix_bytes = [&](const void* data, std::size_t size) {
            const auto* bytes = static_cast<const unsigned char*>(data);
            for (std::size_t i = 0; i < size; ++i) {
                h ^= bytes[i];
                h *= 1099511628211ULL;
            }
        };
        auto mix_u32 = [&](uint32_t v) { mix_bytes(&v, sizeof(v)); };
        auto mix_f32 = [&](float v) {
            if (v == 0.0f) v = 0.0f;
            uint32_t bits = 0;
            std::memcpy(&bits, &v, sizeof(bits));
            mix_u32(bits);
        };
        mix_u32(static_cast<uint32_t>(cmd.cmd_type()));
        const auto& motors = cmd.motor_cmd();
        mix_u32(static_cast<uint32_t>(motors.size()));
        for (const auto& m : motors) {
            mix_u32(static_cast<uint32_t>(m.mode()));
            mix_f32(m.q());
            mix_f32(m.dq());
            mix_f32(m.tau());
            mix_f32(m.kp());
            mix_f32(m.kd());
            mix_f32(m.weight());
        }
        return h;
    }

    void Record(const MotorCommand& cmd) {
        const uint64_t digest = Hash(cmd);
        std::lock_guard<std::mutex> lock(mutex);
        hashes[next] = digest;
        next = (next + 1) % kCapacity;
        if (count < kCapacity) ++count;
    }

    bool Contains(const MotorCommand& cmd) const {
        const uint64_t digest = Hash(cmd);
        std::lock_guard<std::mutex> lock(mutex);
        for (std::size_t i = 0; i < count; ++i) {
            if (hashes[i] == digest) return true;
        }
        return false;
    }
};
}  // namespace detail

class CommandMonitor;

class MotorPublisher {
    booster::robot::ChannelPublisher<MotorCommand> publisher_;
    std::shared_ptr<detail::RecentCommands> sent_ = std::make_shared<detail::RecentCommands>();
    bool initialized_ = false;
    friend class CommandMonitor;
public:
    explicit MotorPublisher(const std::string& name = booster::robot::b1::kTopicJointCtrl)
        : publisher_(name) {}
    ~MotorPublisher() {
        if (initialized_) publisher_.CloseChannel();
    }
    void InitChannel() {
        publisher_.InitChannel();
        initialized_ = true;
    }
    bool Write(const MotorCommand& command) {
        if (!initialized_) return false;
        sent_->Record(command);
        auto msg = command;
        return publisher_.Write(&msg);
    }
};

// Detects competing writers on rt/joint_ctrl after handover by checking whether
// received LowCmd samples match commands recently sent by our MotorPublisher.
class CommandMonitor {
    using Clock = std::chrono::steady_clock;
    std::atomic<bool> armed_{false};
    std::atomic<bool> conflict_{false};
    std::mutex sent_mutex_;
    std::shared_ptr<detail::RecentCommands> sent_;
    Clock::time_point armed_at_{};
    booster::robot::ChannelSubscriber<MotorCommand> subscriber_;

    void OnCommand(const void* raw) {
        if (!raw || !armed_.load(std::memory_order_acquire)) return;
        std::shared_ptr<detail::RecentCommands> sent;
        Clock::time_point armed_at;
        {
            std::lock_guard<std::mutex> lock(sent_mutex_);
            sent = sent_;
            armed_at = armed_at_;
        }
        if (!sent) return;
        if (Clock::now() < armed_at + std::chrono::milliseconds(100)) return;
        const auto& msg = *static_cast<const MotorCommand*>(raw);
        if (!sent->Contains(msg)) {
            conflict_.store(true, std::memory_order_release);
        }
    }
public:
    explicit CommandMonitor(const std::string& topic = booster::robot::b1::kTopicJointCtrl)
        : subscriber_(topic, [this](const void* raw) { OnCommand(raw); }) {
        subscriber_.InitChannel();
    }
    ~CommandMonitor() {
        armed_.store(false, std::memory_order_release);
        subscriber_.CloseChannel();
    }
    void Arm(const MotorPublisher& publisher) {
        {
            std::lock_guard<std::mutex> lock(sent_mutex_);
            sent_ = publisher.sent_;
            armed_at_ = Clock::now();
        }
        conflict_.store(false, std::memory_order_release);
        armed_.store(true, std::memory_order_release);
    }
    bool Conflict() const {
        if (!armed_.load(std::memory_order_acquire)) return false;
        return conflict_.load(std::memory_order_acquire);
    }
};
}  // namespace t1_control
