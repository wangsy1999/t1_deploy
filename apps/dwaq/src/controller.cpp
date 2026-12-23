// Booster T1 DWaQ controller: DDS state, reset/hold, policy scheduling and actuator lifecycle.
#include "t1_dwaq_controller.h"
#include "t1_dds_motion.h"
#include "t1_loop_scheduler.h"
#include "t1_dds_state_cache.h"
#include "t1_monitor_publisher.h"
#include "t1_joint_mapping.h"
#include "t1_config_utils.h"
#include "t1_keyboard.h"
#include "t1_control_signals.h"
#include "t1_control_runtime.h"
#include "t1_motion_service.h"
#include "t1_control_targets.h"
#include "t1_hardware.h"
#include "t1_motor_channel.h"
#include "t1_async_log.h"
#include "t1_gamepad.h"
#include "t1_booster_remote.h"
#include "t1_locomotion_policy.h"
#include "t1_policy_worker.h"
#include "t1_sim_motion.h"

#include <booster/idl/b1/LowCmd.h>
#include <booster/idl/b1/LowState.h>
#include <booster/idl/b1/RemoteControllerState.h>
#include <booster/robot/b1/b1_api_const.hpp>
#include <booster/robot/channel/channel_factory.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <yaml-cpp/yaml.h>

using booster_interface::msg::LowCmd;
using booster_interface::msg::LowState;
using booster_interface::msg::RemoteControllerState;
using Clock = std::chrono::steady_clock;

namespace {
using t1_dwaq_app::DdsMotion;
constexpr std::size_t kJointCount = t1_joints::kJointCount;

struct ResetConfig {
    double reset_seconds = 3;
    std::array<float, kJointCount> default_pos{};
    std::array<float, kJointCount> kp{};
    std::array<float, kJointCount> kd{};
};

ResetConfig LoadConfig(const std::string& path) {
    const auto root = YAML::LoadFile(path);
    ResetConfig config;
    config.reset_seconds = t1_config::ReadResetSeconds(root);
    const auto ids = t1_config::ReadArray<int, kJointCount>(root["joint_ids_map"]);
    const auto positions = t1_config::ReadArray<float, kJointCount>(root["default_joint_pos"]);
    config.kp = t1_config::ReadArray<float, kJointCount>(root["stiffness"]);
    config.kd = t1_config::ReadArray<float, kJointCount>(root["damping"]);
    t1_joints::ValidatePermutation(ids);
    config.default_pos = t1_joints::ToMotorOrder(positions, ids);
    for (std::size_t i = 0; i < kJointCount; ++i) {
        const float q = positions[i];
        if (!std::isfinite(q) || !std::isfinite(config.kp[i]) ||
            !std::isfinite(config.kd[i]) || config.kp[i] < 0 || config.kd[i] < 0)
            throw std::runtime_error("Invalid default position or PD gains in locomotion JSON");
    }
    return config;
}

class DwaqController {
public:
    explicit DwaqController(const ResetConfig& config, const t1_hardware::Limits* hardware,
                            bool read_only, bool booster_remote,
                            t1_policy::Policy* policy, t1_gamepad::Device* gamepad,
                            int domain, std::unique_ptr<DdsMotion> motion)
        : config_(config), hardware_(hardware), read_only_(read_only),
          booster_remote_(booster_remote), domain_(domain),
          state_receiver_(booster::robot::b1::kTopicLowState),
          remote_receiver_(t1_hardware::kTopicRemoteControllerState),
          motion_(std::move(motion)) {
        policy_ = policy;
        gamepad_ = gamepad;
        t1_hardware::EnsureCommandLayout(command);
        if (!read_only_) {
            // On hardware, no actuator writer exists until the explicit 9/Start handover.
            if (!hardware_) InitMotorPublisher();
            telemetry_.Start();
        }
        if (hardware_ && !read_only_) {
            command_monitor_ = std::make_unique<t1_control::CommandMonitor>();
        }
        if (booster_remote_ || !gamepad_) {
            remote_receiver_.Start();
        }
        state_receiver_.Start([this](const LowState& state) { ValidateState(state); },
                              [this] { return hardware_ && (read_only_ || output_armed_); });
    }
    ~DwaqController() {
        state_receiver_.Close();
        remote_receiver_.Close();
        command_monitor_.reset();
    }

    int Run(double duration) {
        reset_seconds = duration;
        const int ready = WaitForInitialState();
        if (ready || read_only_ || t1_control::StopRequested()) return ready;
        InitializeSession();
        t1_control::LoopScheduler<> cycle(t1_control::kControlPeriod, start);
        next_warning = Clock::now();
        int result = 0;
        try {
            while (!t1_control::StopRequested()) {
                if (!ReadState()) { result = 1; break; }
                if (motion_) motion_->Update(state, log);
                char key = 0;
                if (!ReadInput(key)) { result = 1; break; }
                if (key == ' ') break;
                HandleInput(key);
                UpdatePolicy(key);
                PublishTargets();
                cycle.Sleep();
            }
        } catch (const std::exception& error) {
            log.Line() << "Controller error: " << error.what() << '\n';
            result = 1;
        }
        Stop();
        return result;
    }

private:
    int WaitForInitialState() {
        log.Line() << "Waiting for Booster T1 23DOF rt/low_state (10 s timeout)...\n";
        const auto deadline = Clock::now() + t1_control::kStartupTimeout;
        while (!t1_control::StopRequested() && !Snapshot(state)) {
            if (Clock::now() >= deadline) {
                log.Line() << "No valid rt/low_state. Check booster_mujoco/robot, DDS domain, interface and BOOSTER_FASTRTPS_DEFAULT_PROFILES_FILE. "
                           << state_receiver_.Error() << "\n";
                return 1;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        if (t1_control::StopRequested()) return 0;
        if (read_only_) {
            log.Line() << "Read-only hardware check: Booster T1 23DOF joints/IMU/motors OK. No mode switch or LowCmd publication.\n";
            return 0;
        }
        return 0;
    }

    void InitializeSession() {
        t1_hardware::EnsureCommandLayout(command);
        keyboard = std::make_unique<t1_control::Keyboard>();
        control_input = gamepad_ ? &gamepad_->state : booster_remote_ ? &remote_.state : nullptr;
        if (booster_remote_)
            log.Line() << "Booster remote (rt/remote_controller_state): Start=real handover, X=reset, A=policy, Back=stop/exit. Direct stick velocity.\n";
        if (policy_) {
            log.Line() << "Ready. DRY RUN / command output OFF. P: reset preview (" << reset_seconds
                       << " s), R: policy preview; 9/Start: real handover, then P required again. Space / Ctrl+C: exit.\n";
        } else {
            log.Line() << "Ready (RESET-ONLY, no policy loaded). DRY RUN / command output OFF. P: reset preview (" << reset_seconds
                       << " s); 9/Start: real handover, then P/X to reset & hold default pose. Space / Ctrl+C: exit.\n";
        }
        start = Clock::now();
        if (policy_) {
            policy_worker = std::make_unique<PolicyWorker>(
                [&](const PolicyObservation& input, const auto& velocity) {
                    return policy_->Step(input.state, velocity);
                },
                [&] { policy_->Reset(); }, false,
                std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(policy_->dt)));
            log.Line() << "Dry sequence: P -> wait -> R, no 9. Real sequence: 9 -> P -> wait -> R.\n"
                       << "W/S: forward +/-0.1 m/s, A/D: lateral +/-0.1 m/s, Q/E: yaw +/-0.1 rad/s, X: zero velocity.\n";
        } else {
            log.Line() << "Dry sequence: P (preview only). Real sequence: 9/Start -> P/X (reset and hold).\n";
        }
    }

    bool ReadState() {
        if (output_enabled && command_monitor_ && command_monitor_->Conflict())
            throw std::runtime_error("Another rt/joint_ctrl writer published after handover");
        if (!Snapshot(state)) {
            log.Line() << "rt/low_state stale/invalid; stopping. " << state_receiver_.Error() << "\n";
            return false;
        }
        have_remote_ = remote_receiver_.ReadFresh(remote_msg_, std::chrono::milliseconds(500));
        if (hardware_ && !output_enabled && Clock::now() >= next_warning) {
            std::string warning;
            try { CheckHardwareState(state); }
            catch (const std::exception& error) { warning = error.what(); }
            if (warning != preview_warning) {
                log.Line() << (warning.empty() ? "Hardware checks recovered.\n" :
                    "Dry-run warning; real output blocked: " + warning + "\n");
                preview_warning = warning;
            }
            next_warning = Clock::now() + std::chrono::seconds(1);
        }
        return true;
    }

    bool ReadInput(char& key) {
        try {
            key = keyboard->Read(!control_input);
            if (gamepad_) {
                gamepad_->Poll();
            }
            if ((booster_remote_ || !gamepad_) && have_remote_) {
                remote_.Update(remote_msg_);
                if (!control_input) control_input = &remote_.state;
            }
            if (control_input) {
                key = t1_control::SelectAction(key, control_input->Action());
            }
        } catch (const std::exception& error) {
            log.Line() << error.what() << '\n';
            return false;
        }
        return true;
    }

    void HandleInput(char& key) {
        if (motion_ && t1_control::IsSimMotionKey(key)) {
            if (!t1_control::IsSimMotionStartKey(key)) {
                motion_->Select(key, log);
            } else if (output_enabled && policy_active) {
                velocity.fill(0);
                motion_->Start(log);
            } else {
                log.Line() << "SuperMimic: enable output with 9, reset with P, then start DWaQ with R.\n";
            }
            key = 0;
        } else if (!motion_ && !hardware_) {
            if (output_enabled && (key == 'p' || key == 'P')) t1_control::SendSimMotionKey(domain_, 'p');
            if (t1_control::IsSimMotionKey(key)) {
                const bool start_motion = t1_control::IsSimMotionStartKey(key);
                if (start_motion && !(output_enabled && policy_active)) {
                    log.Line() << "SuperMimic: enable output with 9, reset with P, then start DWaQ with R.\n";
                } else if (!t1_control::SendSimMotionKey(domain_, key)) {
                    log.Line() << "Start the controller with './t1 supermimic sim' to play motions.\n";
                } else if (start_motion) {
                    velocity.fill(0);
                }
                key = 0;
            }
        }
        if (key == '9' && !output_enabled) TakeOver();
        if (key == 'p' || key == 'P') BeginReset();
        if ((key == 'r' || key == 'R') && !policy_active) TryStartPolicy();
    }

    void TakeOver() {
        if (booster_remote_ && !t1_control::InputReady(control_input)) {
            log.Line() << "Center Booster remote sticks before Start/9 handover.\n";
        } else {
            if (hardware_) {
                if (!Snapshot(state)) throw std::runtime_error("No fresh state before handover");
                CheckHardwareState(state);
                InitMotorPublisher();
                t1_control::ReleaseMotionService();
                publishing = true;
                output_armed_ = true;
                t1_control::SetDampingTargets(command, true, hardware_->stop_kd);
                if (!WriteMotor(command)) throw std::runtime_error("Initial damping publication failed");
                command_monitor_->Arm(*publisher_);
                if (!Snapshot(state)) throw std::runtime_error("No valid state after switching Booster mode");
                CheckHardwareState(state);
            }
            active = false;
            holding = false;
            policy_active = false;
            velocity.fill(0);
            if (policy_worker) policy_worker->Pause();
            output_enabled = true;
            log.Line() << "Command output ENABLED. Dry preview cleared; damping wait. Press P to reset from measured pose.\n";
        }
    }

    void BeginReset() {
        if (motion_) motion_->Cancel();
        policy_active = false;
        velocity.fill(0);
        if (policy_worker) policy_worker->Pause();
        start_angles = t1_control::JointPositions(state);
        start = Clock::now();
        active = true;
        holding = false;
        log.Line() << "Reset target generated from current joint angles."
                   << (output_enabled ? " Publishing enabled.\n" : " Output disabled; targets only.\n");
    }

    void TryStartPolicy() {
        if (!policy_ || !policy_worker) {
            log.Line() << "Reset-only mode: no ONNX policy loaded. Holding reset pose; press Space / Ctrl+C to exit.\n";
            return;
        }
        const bool pose_ready = t1_control::NearPose(t1_control::JointPositions(state), policy_->DefaultDds());
        if (!active || !holding || (output_enabled && !pose_ready)) {
            log.Line() << "Policy requires completed reset. Dry run: P -> wait -> R. Real output also requires measured pose near training pose.\n";
        } else if (!t1_control::InputReady(control_input)) {
            log.Line() << (booster_remote_ ? "Center sticks before A/policy entry.\n"
                                           : (control_input->HoldRequired()
                                                  ? "Center sticks and release RB before policy entry.\n"
                                                  : "Center sticks before policy entry.\n"));
        } else {
            policy_target = policy_->DefaultDds();
            policy_worker->Begin(hardware_ && output_enabled);
            velocity.fill(0);
            policy_active = true;
            if (!motion_ && !hardware_ && output_enabled) t1_control::SendSimMotionKey(domain_, 'r');
            if (control_input) control_input->BeginPolicy();
            log.Line() << (output_enabled ? "REAL" : "DRY RUN") << " locomotion policy ON; velocity = [0, 0, 0]. P: reset, Space / Ctrl+C: exit.\n";
        }
    }

    void UpdatePolicy(char key) {
        if (policy_active) {
            bool changed = true;
            switch (key) {
                case 'w': case 'W': velocity[0] += 0.1f; break;
                case 's': case 'S': velocity[0] -= 0.1f; break;
                case 'a': case 'A': velocity[1] += 0.1f; break;
                case 'd': case 'D': velocity[1] -= 0.1f; break;
                case 'q': case 'Q': velocity[2] += 0.1f; break;
                case 'e': case 'E': velocity[2] -= 0.1f; break;
                case 'x': case 'X': velocity.fill(0); break;
                default: changed = false;
            }
            const auto previous_velocity = velocity;
            if (control_input) velocity = policy_->GamepadVelocity(control_input->ControlVelocity(key));
            policy_->ClampVelocity(velocity);
            if (changed || (control_input && velocity != previous_velocity &&
                            (Clock::now() >= next_input_log_ || velocity == std::array<float, 3>{0, 0, 0}))) {
                log.Line() << "Velocity: " << velocity[0] << ", " << velocity[1] << ", " << velocity[2] << '\n';
                next_input_log_ = Clock::now() + std::chrono::milliseconds(200);
            }
            const auto& motors = t1_hardware::MotorStates(state);
            PolicyObservation input;
            for (std::size_t i = 0; i < kJointCount; ++i) {
                input.state.q[i] = motors[i].q();
                input.state.dq[i] = motors[i].dq();
            }
            input.state.quaternion = t1_hardware::RpyToQuaternion(state.imu_state().rpy());
            std::copy_n(state.imu_state().gyro().begin(), 3, input.state.omega.begin());
            policy_worker->Submit(input, velocity);
            if (auto latest = policy_worker->Latest()) policy_target = latest->target;
        }
    }

    void PublishTargets() {
        telemetry_.PublishEnable(output_enabled);
        if (!active) {
            if (hardware_ && output_enabled) {
                t1_control::SetDampingTargets(command, true, hardware_->stop_kd);
                if (!WriteMotor(command)) throw std::runtime_error("Damping DDS publication failed");
                publishing = true;
            }
            return;
        }
        const double elapsed = std::chrono::duration<double>(Clock::now() - start).count();
        const double u = t1_control::ResetProgress(elapsed, reset_seconds);
        const auto positions = policy_active ? policy_target :
            t1_control::InterpolateResetPose(start_angles, config_.default_pos, u);
        t1_control::SetPositionTargets(command, positions,
            policy_active ? policy_->kp : config_.kp, policy_active ? policy_->kd : config_.kd);
        if (motion_) motion_->Apply(command);
        if (hardware_ && output_enabled) {
            if (!Snapshot(state))
                throw std::runtime_error("Hardware state invalid before command publication: " + state_receiver_.Error());
            hardware_->PrepareCommand(command);
        }
        if (output_enabled) telemetry_.PublishTarget(command);
        else telemetry_.PublishPreview(command);
        if (output_enabled) {
            if (!WriteMotor(command)) throw std::runtime_error("LowCmd DDS publication failed");
            publishing = true;
        }
        if (u == 1.0 && !holding) {
            log.Line() << "Target interpolation complete."
                       << (output_enabled ? " Holding default pose.\n" : " Output disabled; target only.\n");
            holding = true;
        }
    }

    void ReleaseOutput() {
        if (!publishing) return;
        t1_control::SetDampingTargets(command, hardware_ != nullptr,
                                      hardware_ ? hardware_->stop_kd : 0);
        const auto deadline = Clock::now() + std::chrono::duration<double>(hardware_ ? hardware_->damping_seconds : 0);
        do {
            if (!WriteMotor(command) && hardware_)
                log.Line() << "Damping command DDS publication failed; execution is unconfirmed.\n";
            if (hardware_) std::this_thread::sleep_for(t1_control::kControlPeriod);
        } while (Clock::now() < deadline);
        publishing = false;
    }

    void Stop() {
        if (!motion_ && !hardware_ && output_enabled) t1_control::SendSimMotionKey(domain_, 'p');
        if (policy_worker) policy_worker->Pause();
        ReleaseOutput();
        telemetry_.PublishEnable(false);
        policy_worker.reset();
        keyboard.reset();
    }

    void CheckHardwareState(const LowState& current) const {
        hardware_->CheckState(current, have_remote_ ? &remote_msg_ : nullptr);
    }

    void InitMotorPublisher() {
        if (publisher_) return;
        publisher_ = std::make_unique<t1_control::MotorPublisher>(booster::robot::b1::kTopicJointCtrl);
        publisher_->InitChannel();
    }

    bool WriteMotor(const LowCmd& cmd) {
        if (!publisher_ || (hardware_ && !output_armed_))
            throw std::runtime_error("Actuator publication requires explicit 9/Start handover");
        return publisher_->Write(cmd);
    }

    void ValidateState(const LowState& current) const {
        if (hardware_) {
            if (read_only_ || output_armed_) CheckHardwareState(current);
            else t1_hardware::CheckTelemetryState(current);
        } else {
            t1_hardware::CheckTelemetryState(current);
        }
    }

    bool Snapshot(LowState& out) {
        return state_receiver_.ReadFresh(out,
            std::chrono::duration<double, std::milli>(hardware_ ? hardware_->timeout_ms : 500));
    }

    t1_gamepad::Device* gamepad_ = nullptr;
    t1_policy::Policy* policy_ = nullptr;
    const ResetConfig config_;
    const t1_hardware::Limits* hardware_ = nullptr;
    bool read_only_ = false;
    bool booster_remote_ = false;
    const int domain_;
    t1_booster_remote::Input remote_;
    RemoteControllerState remote_msg_{};
    bool have_remote_ = false;
    Clock::time_point next_input_log_{};
    std::atomic<bool> output_armed_{false};
    std::unique_ptr<t1_control::CommandMonitor> command_monitor_;
    std::unique_ptr<t1_control::MotorPublisher> publisher_;
    t1_control::MonitorPublisher telemetry_;
    t1_control::DdsStateCache<LowState> state_receiver_;
    t1_control::DdsStateCache<RemoteControllerState> remote_receiver_;
    std::unique_ptr<DdsMotion> motion_;

    struct PolicyObservation {
        t1_policy::State state;
        uint64_t sequence = 0;
    };
    using PolicyWorker = t1_inference::PolicyWorker<PolicyObservation, t1_policy::Joints>;
    std::unique_ptr<t1_control::Keyboard> keyboard;
    t1_gamepad::State* control_input = nullptr;
    t1_control::AsyncLog log;
    LowState state{};
    LowCmd command{};
    std::array<float, kJointCount> start_angles{};
    t1_policy::Joints policy_target{};
    std::array<float, 3> velocity{};
    Clock::time_point start{}, next_warning{};
    std::string preview_warning;
    double reset_seconds = 3;
    bool active = false, output_enabled = false, publishing = false;
    bool holding = false, policy_active = false;
    std::unique_ptr<PolicyWorker> policy_worker;
};

}  // namespace

namespace t1_dwaq_app {
namespace {
int CheckPolicy(const Options& options) {
    t1_policy::Policy policy(options.config);
    t1_policy::State state;
    state.q = policy.DefaultDds();
    const auto target = policy.Step(state, {0, 0, 0});
    std::cout << "Policy OK: " << policy.Interface() << ", dt=" << policy.dt << " s\nDDS targets:";
    for (float q : target) std::cout << ' ' << q;
    std::cout << '\n';
    return 0;
}

int CheckJoystick(const Options& options) {
    t1_gamepad::Device gamepad(options.joystick.empty() ? "/dev/input/js0" : options.joystick, true, false);
    std::cout << "Gamepad: " << gamepad.Description() << '\n';
    t1_gamepad::CheckInput(gamepad, t1_control::stop_requested);
    return 0;
}

int RunControlSession(const Options& options) {
    const bool read_only = options.mode == Mode::ReadOnly;
    std::unique_ptr<t1_gamepad::Device> gamepad;
    if (!options.joystick.empty()) {
        gamepad = std::make_unique<t1_gamepad::Device>(options.joystick, true, false);
        std::cout << "Gamepad: " << gamepad->Description() << '\n';
    }
    const auto config = LoadConfig(options.config);
    std::cout << "Loaded locomotion configuration: " << options.config << '\n';
    std::unique_ptr<t1_policy::Policy> policy;
    if (!read_only && !options.reset_only) {
        policy = std::make_unique<t1_policy::Policy>(options.config);
        std::cout << "Loaded locomotion policy, period " << policy->dt << " s\n";
    } else if (options.reset_only) {
        std::cout << "Reset-only mode: skipping ONNX policy load.\n";
    }
    std::unique_ptr<t1_hardware::Limits> hardware_limits;
    if (options.hardware) {
        hardware_limits = std::make_unique<t1_hardware::Limits>(YAML::LoadFile(options.config));
        for (std::size_t i = 0; i < kJointCount; ++i)
            if (config.default_pos[i] < hardware_limits->lower[i] + 0.01f ||
                config.default_pos[i] > hardware_limits->upper[i] - 0.01f)
                throw std::runtime_error("Reset pose outside hardware joint limits");
    }
    std::unique_ptr<DdsMotion> motion;
    if (!options.hardware && !read_only) {
        const auto request_fd = std::getenv("T1_MOTION_REQUEST_FD");
        const auto reply_fd = std::getenv("T1_MOTION_REPLY_FD");
        if (request_fd && reply_fd) {
            motion = std::make_unique<DdsMotion>(t1_control::ParseInteger(request_fd),
                                                 t1_control::ParseInteger(reply_fd));
        }
    }
    booster::robot::ChannelFactory::Instance()->Init(options.domain, options.interface);
    DwaqController controller(config, hardware_limits.get(), read_only, options.hardware && !read_only,
                              policy.get(), gamepad.get(), options.domain, std::move(motion));
    return controller.Run(config.reset_seconds);
}
}  // namespace

int RunController(const Options& options) {
    t1_control::InstallSignalHandlers();
    if (options.mode == Mode::CheckPolicy) return CheckPolicy(options);
    if (options.mode == Mode::CheckJoystick) return CheckJoystick(options);
    return RunControlSession(options);
}
}  // namespace t1_dwaq_app
