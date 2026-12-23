# Parkour Depth World Model 推理

新增入口 `./t1 world_model`，复用现有 C++ Parkour 控制循环与 RealSense 采集线程。原来的 `parkour`、`hybrid` 配置保持独立。

## 启动

```bash
# 离线连续推理，不初始化 DDS 或打开相机
./t1 world_model check

# 先启动原有共享仿真，再另开终端启动控制器
python apps/simulation/sim.py --mujoco-root /path/to/booster_mujoco
./t1 world_model sim

# 实机默认空跑；RealSense 由 C++ 自动打开
./t1 world_model real eth0
```

仿真默认启用跟随视角、深度预览和 `mixed` 地形。可用 `--no-follow`、`--no-depth-preview` 关闭相应功能，或 `--terrain original` 切回原场景。

`t1_world_model.json` 的 `simulation_depth.gaussian_kernel` 和 `gaussian_sigma` 控制模型的仿真深度模糊。默认是 3×3、σ=1.0，核大小设为 `0` 关闭模糊。重启控制器后生效。若同时查看 MuJoCo 深度预览，在启动模拟器时加 `--depth-preview-config apps/world_model/config/t1_world_model.json`，让预览读取相同参数。

按键与 Parkour 一致：仿真 `9 → p → 等待 → r`；实机遥控器 `X → 等待 → A` 空跑，`Start → X → 等待 → A` 接管，`Select` 停止。实机需原生 librealsense2 SDK，先退出独立相机预览。

仿真中可以在 `t1_world_model.json` 将 `sim_fall_exit.enabled` 设为 `true`。策略运行时，躯干相对竖直方向的倾角超过 `sim_fall_exit.max_tilt_rad`，控制器就会退出。默认关闭，默认阈值为 1.0 rad（约 57°）。重启控制器后读取配置。

实机使用同一文件中的 `real_fall_exit.enabled`，默认开启，阈值由 `real_fall_exit.max_tilt_rad` 设置，默认 1.0 rad。主 IMU 在接管前和接管后检查倾角，躯干 IMU 在策略运行时检查倾角。接管后触发时，控制器发送阻尼指令再退出。两个模式的配置分别在启动时读取。

## 模型与数据

- 训练运行：`t1_parkour_depth_world_model/20261123_175135_wm`，自动选择其中编号最大的 `model_12000.pt`。
- 模型：`apps/world_model/models/actor.onnx`；推理及硬件参数：`apps/world_model/config/t1_world_model.json`。
- 输入 `observations [1,5376]`：768 个本体历史值，随后是从旧到新排列的 8 张 18×32 深度图。本体项顺序为角速度、重力、速度指令、相对关节角、关节速度、上次动作，各项均保存从旧到新的 8 帧。
- 输入 `belief [1,256]`；输出 `actions [1,29]`、`next_belief [1,256]`。推理线程每步更新循环状态，复位后清零。
- 深度图每隔 5 个控制步（100 ms）取一张，最新一张固定延迟 1 个控制步（20 ms）。历史初次填充使用首张有效图像。部署使用相机原始可见场景，不添加训练时的随机遮挡或 blackout。
- 关节顺序沿用相同 torso-root URDF 的映射；默认姿态、PD 增益、动作缩放取自本次运行保存的 `params/env.yaml`，不沿用旧 Parkour 的数值。`last_action` 使用网络原始输出，与训练动作配置一致。
- 模型训练的动作处理未设置目标限幅；部署仍保留关节目标及硬件限制，配置中已明确分离。相机预处理从本次训练配置对齐3×3高斯模糊；实机仍沿用现有裁剪、补洞流程，需核对安装姿态。

导出参数、SHA256 和精度核对记录保存在 `apps/world_model/config/export_metadata.json`。运行推理只需要 ONNX Runtime，不需要 PyTorch、Isaac Lab、teacher、critic 或训练目录。

## 重新导出

使用具备 PyTorch、ONNX、ONNX Runtime、PyYAML 的训练 Python 环境：

```bash
python apps/world_model/export_policy.py /path/to/training/run \
    --instinct-root /path/to/InstinctLab
```

脚本读取训练目录，在本应用下生成 ONNX 与部署配置。它严格加载检查点参数，并核对连续循环推理、遮挡输入和状态重置的 PyTorch/ONNX 输出。导出支持当前的 8 帧深度和旧的单帧深度，均要求固定的本体观测布局和 256 维循环状态。

本次导出的 40 步 PyTorch/ONNX 对比中，动作最大绝对误差约 `1.31e-6`，循环状态约 `2.85e-6`。另以 105 步离线序列核对 C++ 深度历史打包、循环状态复位和关节目标换算，关节目标最大绝对误差约 `1.55e-6 rad`。

来源与原始项目许可证见 [ORIGIN.md](../ORIGIN.md) 和 [LICENSE.InstinctLab](../apps/world_model/LICENSE.InstinctLab)。
