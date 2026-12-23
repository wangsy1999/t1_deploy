# Booster T1 23DOF 硬件控制与验证边界

低层通信基于 `booster_robotics_sdk`（FastDDS）：
- 订阅状态话题：`rt/low_state`（`booster_interface::msg::LowState`，23 关节 `motor_state_serial` + Trunk `imu_state`）
- 发布控制话题：`rt/joint_ctrl`（`booster_interface::msg::LowCmd`，`CmdType::SERIAL`，23 关节）
- 遥控器话题：`rt/remote_controller_state`（`booster_interface::msg::RemoteControllerState`）
- 模式切换：`booster::robot::b1::B1LocoClient::ChangeMode(booster::robot::RobotMode::kCustom)`

## 接管过程

程序启动时默认空跑：不按 `9` 即可按 `p` 预览复位、按 `r` 进行策略推理，目标仅发往监控话题（`rt/t1/dry_run_target`）。
空跑只检查状态完整性与新鲜度，硬件就绪异常以警告显示；不发送 `rt/joint_ctrl`。

显式按键盘 `9` 或 Booster 遥控器 `Start` 后：
1. 执行完整硬件检查（23 关节有限值、温度、Trunk IMU 倾角与遥控器急停位）；
2. 通过 `B1LocoClient::ChangeMode(RobotMode::kCustom)` 切换低层控制模式；
3. 下发初始阻尼指令，并启用 `CommandMonitor` 监测 `rt/joint_ctrl` 上是否出现其他发布者；
4. 清除空跑预览状态，等待重新按 `p` / `X` 平滑复位至默认姿态后，再按 `r` / `A` 启动真实策略。

## 当前软件检查

配置的 `hardware` 段使用 Booster T1 23DOF DDS 关节顺序（与 `booster::robot::b1::JointIndex` 及 `T1_23dof.xml` 一致）：
- 检查 `motor_state_serial`（至少 23 关节）的 `q`/`dq`/`tau_est` 有限性及电机温度阈值（默认 70°C）。
- 检查 Trunk IMU 的 `rpy` 与 `gyro` 有限性，以及机体倾角 `cos(roll)*cos(pitch) >= cos(max_tilt)`（默认 1 rad）。
- `hardware.limit_target_position` 开启时，将下发目标角度夹紧至 `joint_lower`/`joint_upper`（默认采用 `T1_23dof.xml` 关节限位）。
- DWaQ 从 `apps/dwaq/config/t1_locomotion.json`、Parkour 从 `apps/parkour/config/t1_parkour.json` 各自读取 `hardware` 设置。

## 停止行为

空格、Ctrl+C、SIGHUP/SIGTERM、Booster 遥控器 `Back/Select`、输入读取失败或软件检查故障均会触发停止。
已接管后发送 `mode=1, weight=1, Kp=0, tau=0, dq=0, Kd=stop_kd` 的阻尼命令约 `damping_seconds`（默认 0.5 秒），然后退出。
退出不会自动恢复高层的 Walking/Prepare 模式，现场停止和吊装保护请按 Booster T1 交付文档执行。
