#pragma once

#include "t1_control_signals.h"
#include <chrono>
#include <stdexcept>
#include <string>
#include <thread>
#include <booster/robot/b1/b1_loco_client.hpp>

namespace t1_control {
// Switch Booster high-level motion service to kCustom mode for low-level joint control.
template<class Client>
void ReleaseMotionService(Client& client, const volatile std::sig_atomic_t& stopped) {
    client.Init();
    for (int attempt = 0; attempt < 5 && !stopped; ++attempt) {
        const int32_t res = client.ChangeMode(booster::robot::RobotMode::kCustom);
        if (res == 0 && !stopped) return;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    throw std::runtime_error("Booster B1LocoClient ChangeMode(kCustom) failed");
}

inline void ReleaseMotionService() {
    booster::robot::b1::B1LocoClient client;
    ReleaseMotionService(client, stop_requested);
}
}  // namespace t1_control
