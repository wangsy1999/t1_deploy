# t1_deploy

Booster T1 23DOF 的 C++ 策略控制、Booster MuJoCo 仿真入口和网页监控。当前 `main` 使用 CPU ONNX Runtime 与 `booster_robotics_sdk`（FastDDS）。

| 控制器 | 用途 |
| --- | --- |
| `dwaq` | DreamWaQ 行走策略 |
| `parkour` | 深度视觉越障策略 |
| `hybrid` | DWaQ 站立/后退，持续前进时切换到 Parkour |
| `depth_recovery` | 显式深度重建策略，支持独立重建预览和离线测试 |

以下命令默认在项目根目录执行。一次只运行一个控制器；仿真与控制器须同机、同用户，DDS 域号一致。

> **注意**：当前 C++ 控制器、配置与监控已切换为 **Booster T1 23DOF**。仓库内原有 ONNX 模型文件需替换为对应的 T1 23DOF 模型后才能通过 `./t1 ... check` 离线推理检查。

## 1. 安装依赖与编译

### ARM64 机器人：自动安装、编译

```bash
bash scripts/setup_robot.sh --booster-sdk /path/to/booster_robotics_sdk
```

缺少依赖时自动下载并安装，随后编译到 `build/`、安装到 `install/`，不启动控制程序。
依赖保存在 `~/.local/share/t1-deploy/aarch64/`，下载缓存在 `~/.cache/t1-deploy/robot-arm64/`。详细说明见 [机器人环境配置](docs/ROBOT_SETUP.md)。

### Linux 开发机：手动编译

准备 CMake ≥ 3.16、C++17 编译器、`booster_robotics_sdk`（静态库 `lib/<arch>/libbooster_robotics_sdk.a` 与头文件）、Boost、yaml-cpp、OpenCV（core/imgproc/photo）和与本机架构匹配的 ONNX Runtime C/C++ SDK。网页监控另需 Python、NumPy、OpenCV、`booster_robotics_sdk_python`（`pip install booster_robotics_sdk_python`）；视频录制需支持 `libx264` 的 FFmpeg。

CMake 默认自动查找同级目录 `../booster_robotics_sdk` 及 `/usr/local`，也可用 `-DBOOSTER_SDK_DIR=` 指定：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DONNXRUNTIME_ROOT=/path/to/onnxruntime \
  -DBOOSTER_SDK_DIR=/home/wsy/rl/booster_robotics_sdk \
  -DCMAKE_INSTALL_PREFIX="$PWD/install"
cmake --build build -j4
```

实机 Parkour/Hybrid 需要 **librealsense2 C++ SDK**，配置时增加 `-DT1_REQUIRE_REALSENSE=ON`。

### 离线检查、安装与打包

```bash
./t1 dwaq check
./t1 parkour check
./t1 hybrid check

cmake --install build            # 可选：生成 install/
(cd build && cpack -G TGZ)       # 可选：生成当前架构的安装压缩包
```

源码根目录的 `./t1` 使用 `build/`，安装目录的 `./t1` 使用 `install/bin/`，并自动设置 `BOOSTER_FASTRTPS_DEFAULT_PROFILES_FILE` 指向 `fastdds_profile.xml`。

## 2. Booster MuJoCo 仿真与 F710

外部 `booster_mujoco` 需已编译 C++ 仿真器 `simulate/build/booster_mujoco`，并包含 `booster_robots/t1/T1_23dof.xml` 与 `scene.xml`。

DDS 话题与 `booster_mujoco` / `booster_robotics_sdk` 一致：
- 控制指令发布：`rt/joint_ctrl`（`booster_interface::msg::LowCmd`，`SERIAL`，23 关节）
- 状态订阅：`rt/low_state`（`booster_interface::msg::LowState`，23 关节 + Trunk IMU）
- 遥控器订阅：`rt/remote_controller_state`（`booster_interface::msg::RemoteControllerState`）
- 仿真深度图订阅：`rt/depthimage`（`sensor_msgs::msg::Image`，`mono8`）

**终端一：启动仿真。** 默认读取同级目录 `../booster_mujoco`（可用 `--mujoco-root` 覆盖）：

```bash
python3 apps/simulation/sim.py \
  --mujoco-root /home/wsy/rl/booster_mujoco --domain 1 --terrain mixed
```

**终端二：选择一个控制器。** F710 切到 XInput，MODE 灯熄灭；设备路径按实际情况替换：

```bash
./t1 joystick /dev/input/js0                 # 可先只读检查手柄

./t1 dwaq sim --joystick /dev/input/js0
# 或
./t1 parkour sim --joystick /dev/input/js0
# 或
./t1 hybrid sim --joystick /dev/input/js0
```

不用手柄时省略 `--joystick`：键盘 `9 → p → 等待复位完成 → r`；`w/s` 调前后速度、`q/e` 调转向、`x` 清零，DWaQ 另支持 `a/d` 横移。空格或 Ctrl+C 退出。

常用仿真选项：

| 选项 | 功能 |
| --- | --- |
| `--mujoco-root DIR` | 指定 `booster_mujoco` 路径（默认 `../booster_mujoco`） |
| `--domain / -i N` | DDS 域号（默认 `1`） |
| `--interface / -n IF` | DDS 网卡（默认 `lo`） |
| `--robot / -r t1\|k1` | 机器人模型（默认 `t1`） |
| `--terrain` | `original\|flat\|mixed\|platforms\|stones\|gaps\|stairs\|hurdles`（默认 `mixed`） |
| `--scene / -s FILE` | 直接指定 MuJoCo scene XML |
| `--fastdds-profile FILE` | 指定 FastDDS 配置文件（默认自动加载 `fastdds_profile.xml`） |

地形尺寸见 [terrain.json](apps/simulation/terrain.json)。

## 3. 实机运行

将示例 `eth0` 替换为连接控制板的实际网卡。实机使用 DDS 域 `0`，Booster 遥控器（`rt/remote_controller_state`）控制；F710 仅用于仿真。首次输出前按 [硬件说明](docs/HARDWARE.md) 检查模型、关节配置和现场保护。

```bash
./t1 interfaces         # 查看网卡
./t1 read-only eth0     # 只读检查 rt/low_state，不接管

./t1 dwaq real eth0
# 或
./t1 parkour real eth0
# 或
./t1 hybrid real eth0
```

启动时输出关闭。接管（按 `9` 或遥控器 `Start`）时通过 `booster::robot::b1::B1LocoClient::ChangeMode(RobotMode::kCustom)` 切换至低层自定义控制模式，清除空跑预览并进入阻尼等待，随后需重新按 `p` / `X` 复位后再按 `r` / `A` 启动策略。按 `Back/Select` 或键盘空格/Ctrl+C 停止并发送阻尼指令后退出。

## 4. 网页监控、相机预览与录制

```bash
# 仿真
python3 apps/monitor/joint_monitor.py \
  --domain 1 --interface lo --host 127.0.0.1 --port 8765

# 实机
./t1 monitor eth0 0.0.0.0 8765
```

网页监控依赖 `booster_robotics_sdk_python`（`pip install booster_robotics_sdk_python`），显示 23 个 T1 关节、温度、实际/目标曲线、Trunk IMU 以及 Policy 深度预览与录制。详情见 [网页与录制说明](docs/WEB.md)。

## 5. 配置与验证

| 配置 | 路径 |
| --- | --- |
| DWaQ | [t1_locomotion.json](apps/dwaq/config/t1_locomotion.json) |
| Parkour | [t1_parkour.json](apps/parkour/config/t1_parkour.json) |
| Hybrid | [t1_hybrid.json](apps/hybrid/config/t1_hybrid.json) |
| World Model | [t1_world_model.json](apps/world_model/config/t1_world_model.json) |
| Depth Recovery | [t1_depth_recovery.json](apps/depth_recovery/config/t1_depth_recovery.json) |
| Height Map | [t1_height_map.json](apps/height_map/config/t1_height_map.json) |
| 相机预处理 | [realsense_parkour.json](apps/parkour/config/realsense_parkour.json) |

```bash
python3 -m unittest discover -s tests -p 'test_*.py' -v
```
