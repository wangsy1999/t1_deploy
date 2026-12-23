#pragma once

#include <atomic>
#include <string>
#include <booster/idl/b1/LowCmd.h>
#include <booster/robot/b1/b1_api_const.hpp>
#include <booster/robot/channel/channel_publisher.hpp>
#include <booster/robot/channel/channel_subscriber.hpp>

namespace t1_control {
using MotorCommand = booster_interface::msg::LowCmd;

class MotorPublisher {
    booster::robot::ChannelPublisher<MotorCommand> publisher_;
    bool initialized_ = false;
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
        auto msg = command;
        return publisher_.Write(&msg);
    }
};

// Detects competing writers on rt/joint_ctrl after handover using DDS endpoint discovery.
class CommandMonitor {
    std::atomic<bool> armed_{false};
    booster::robot::ChannelSubscriber<MotorCommand> subscriber_;
public:
    explicit CommandMonitor(const std::string& topic = booster::robot::b1::kTopicJointCtrl)
        : subscriber_(topic, [](const void*) {}) {
        subscriber_.InitChannel();
    }
    ~CommandMonitor() {
        subscriber_.CloseChannel();
    }
    void Arm(const MotorPublisher&) {
        armed_.store(true);
    }
    bool Conflict() const {
        if (!armed_.load()) return false;
        return subscriber_.GetMatchedPublicationsCount() > 1;
    }
};
}  // namespace t1_control
