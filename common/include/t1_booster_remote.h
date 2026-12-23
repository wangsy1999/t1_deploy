#pragma once

#include "t1_gamepad.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <booster/idl/b1/RemoteControllerState.h>

namespace t1_booster_remote {
// Booster RemoteControllerState (topic rt/remote_controller_state).
// Built-in remote uses direct stick velocity after policy entry, without an RB gate.
class Input {
    bool initialized_ = false;
public:
    t1_gamepad::State state{true, false};
    void Update(const booster_interface::msg::RemoteControllerState& msg) {
        const float axes[4] = {msg.lx(), msg.ly(), msg.rx(), msg.ry()};
        for (float axis : axes) {
            if (!std::isfinite(axis) || std::abs(axis) > 1.05f)
                throw std::runtime_error("Invalid Booster remote axis; stopping");
        }
        auto js = [](float v) {
            return static_cast<short>(std::lround(std::clamp(v, -1.f, 1.f) * 32767.f));
        };
        // booster_sdk_bridge aligns ly so forward is positive; State::Velocity negates ABS_Y.
        state.Axis(ABS_X, js(msg.lx()));
        state.Axis(ABS_Y, js(-msg.ly()));
        state.Axis(ABS_RX, js(msg.rx()));
        const bool initial = !initialized_;
        state.Button(BTN_START, msg.start(), initial);  // Start = real handover
        state.Button(BTN_X, msg.x(), initial);          // X = reset
        state.Button(BTN_A, msg.a(), initial);          // A = policy
        state.Button(BTN_Y, msg.y(), initial);          // Y = zero velocity
        // A held Back/Select must stop even in the first received packet.
        state.Button(BTN_B, msg.back(), false);         // Back/Select = stop/exit
        initialized_ = true;
    }
};
}  // namespace t1_booster_remote
