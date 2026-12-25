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
void ReleaseMotionService(Client& client, const volatile std::sig_atomic_t& stopped, bool init = true) {
    if (init) client.Init();
    for (int attempt = 0; attempt < 5 && !stopped; ++attempt) {
        const int32_t res = client.ChangeMode(booster::robot::RobotMode::kCustom);
        if (res == 0 && !stopped) return;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    throw std::runtime_error("Booster B1LocoClient ChangeMode(kCustom) failed");
}

inline void ReleaseMotionService() {
    // Keep B1LocoClient alive for process lifetime so its internal DDS RPC subscriber
    // listener is never destroyed while FastDDS threads are receiving packets.
    static booster::robot::b1::B1LocoClient client;
    static bool initialized = false;
    if (!initialized) {
        client.Init();
        initialized = true;
    }
    ReleaseMotionService(client, stop_requested, false);
}
}  // namespace t1_control
