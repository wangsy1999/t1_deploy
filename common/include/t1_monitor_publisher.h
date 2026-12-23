#pragma once

#include "t1_hardware.h"
#include <booster/robot/channel/channel_publisher.hpp>

namespace t1_control {
using MonitorCommand = booster_interface::msg::LowCmd;

inline MonitorCommand EnableStatus(bool enabled) {
    MonitorCommand status{};
    t1_hardware::EnsureCommandLayout(status);
    for (std::size_t joint = 0; joint < t1_joints::kJointCount; ++joint)
        status.motor_cmd()[joint].mode(enabled ? 1 : 0);
    return status;
}

inline MonitorCommand PreviewTarget(const MonitorCommand& command) {
    auto preview = command;
    t1_hardware::EnsureCommandLayout(preview);
    for (auto& motor : preview.motor_cmd()) motor.mode(0);
    return preview;
}

// Telemetry only. This class never creates a motor-command publisher.
class MonitorPublisher {
public:
    MonitorPublisher()
        : targets_("rt/t1/reset_target"),
          previews_("rt/t1/dry_run_target"),
          enables_("rt/t1/reset_enable") {}
    ~MonitorPublisher() {
        if (started_) {
            targets_.CloseChannel();
            previews_.CloseChannel();
            enables_.CloseChannel();
        }
    }
    void Start() {
        targets_.InitChannel();
        previews_.InitChannel();
        enables_.InitChannel();
        started_ = true;
    }
    void PublishEnable(bool enabled) {
        if (!started_) return;
        auto msg = EnableStatus(enabled);
        enables_.Write(&msg);
    }
    void PublishTarget(const MonitorCommand& command) {
        if (!started_) return;
        auto target = command;
        t1_hardware::EnsureCommandLayout(target);
        targets_.Write(&target);
    }
    void PublishPreview(const MonitorCommand& command) {
        if (!started_) return;
        auto preview = PreviewTarget(command);
        previews_.Write(&preview);
    }
private:
    booster::robot::ChannelPublisher<MonitorCommand> targets_, previews_, enables_;
    bool started_ = false;
};
}  // namespace t1_control
