# 显式深度重建策略

`./t1 depth_recovery` 使用训练目录
`t1_parkour_depth_recovery/20261124_212041/model_15000.pt`。
策略及相机配置在 `apps/depth_recovery/config/`，与原来的 `world_model` 独立。
运行只需要 CPU ONNX Runtime；导出才需要训练环境。

## 运行模型

```bash
cmake --build build -j4
./t1 depth_recovery check  # 50 步离线推理，不打开 DDS 或相机

# 终端一：共享 MuJoCo
python3 apps/simulation/sim.py --mujoco-root /home/wsy/rl/booster_mujoco \
  --depth-preview-config apps/depth_recovery/config/t1_depth_recovery.json

# 终端二：控制器
./t1 depth_recovery sim --joystick /dev/input/js0
# 无手柄则省略 --joystick，键盘 9 → p → 等待复位 → r

# 实机默认空跑，按 Parkour 的遥控器流程使能
./t1 depth_recovery real eth0
```

动作策略复用 C++ Parkour 循环；输入为 `observations[1,5376]` 和
`belief[1,256]`，输出为动作和下一循环状态。768 维本体历史后接 8 张
18×32 深度图，深度历史间隔 5 步，最新图延迟 1 步。
默认姿态、动作缩放和 PD 增益从该运行的 `params/env.yaml` 提取。
当前开发机构建未发现原生 RealSense SDK，实机相机运行前须按 README 安装并重新编译。

## 单独查看重建效果

预览程序只接收数据、运行重建解码器和保存结果，不发送运动命令。
需要 Python 的 `numpy`、`onnxruntime`、`opencv-python`（无窗口运行可用 headless 版）。
启动器优先使用 `G1_RECOVERY_PYTHON`，其次 `PYTHON_BIN`，再查找
`~/miniconda3/envs/instinctlab/bin/python`，最后使用 `python3`。

先启动上面的 MuJoCo，再分别运行：

```bash
# 终端二：接收并显示实际策略的重建结果，默认录制 60 秒，Q 提前结束
./t1 depth_recovery reconstruct --live --seconds 60 --output logs/recovery-live

# 终端三：启用本机预览数据发送，并按正常流程启动策略
T1_RECOVERY_PREVIEW_PORT=9873 ./t1 depth_recovery sim --joystick /dev/input/js0
```

四列依次是：

1. **Measured**：策略输入中最新的深度图，已包含裁剪、滤波及历史延迟。
2. **Predicted**：循环状态解码出的完整深度预测。
3. **Restored (policy)**：`输入 × (1 − 损坏概率) + 预测 × 损坏概率`，控制策略实际使用的重建图。
4. **Damage probability**：模型预测的逐像素损坏概率。

所有图使用固定 0～1 配色；深度值乘 2.5 得到米，损坏概率为 0～1。
接收程序使用控制器发送的实际 posterior，不另起循环状态估计；UDP 丢帧不会改变所显示帧的重建。
数据仅发送到 `127.0.0.1`，不开启环境变量时不发送。自定义端口时，接收端同时指定 `--port`。
数据只在策略执行推理时产生，15 秒没有收到首帧会报错；复位完成并启动策略后再开接收端也可以。
实机同样可通过此变量开启预览，相机仍由 C++ 独占采集。

结果目录包含 `comparison.png`、`reconstruction.npz`、`metrics.json`。
PNG 选取平均损坏概率最高的一帧；有干净参考图时选取输入误差最大的一帧。
NPZ 保存全部接收帧的观测、posterior 和重建结果，可独立回放：

```bash
./t1 depth_recovery reconstruct --input logs/recovery-live/reconstruction.npz \
  --output logs/recovery-replay
```

没有图形桌面时添加 `--no-window`，仍保存 PNG、NPZ 和 JSON。
没有干净参考深度时，预览只能检查重建行为，不能评估真实重建准确率。
部署默认不注入人工遮挡，也不改变相机输入；若要观察遮挡恢复，需要实际受损输入或离线测试序列。

## 胸口虚拟 box 测试

启动 MuJoCo 时加 `--chest-box`，其它两个终端的控制器与重建预览命令不变：

```bash
G1_SIM_PYTHON=/home/wsy/miniconda3/envs/booster/bin/python \
python3 apps/simulation/sim.py --mujoco-root /home/wsy/rl/booster_mujoco \
  --depth-preview-config apps/depth_recovery/config/t1_depth_recovery.json \
  --chest-box
```

MuJoCo 窗口内显示橙色半透明箱体，默认贴在胸前、随躯干运动。
点击 MuJoCo 窗口后按 **V**，同时切换箱体显示与深度遮挡。
可先按 V 关掉，启动策略及重建预览后，再按 V 让箱体出现。
注意控制器按键仍在控制器终端输入，V 在 MuJoCo 窗口输入。

默认宽 0.22 m、高 0.14 m、厚 0.08 m，中心在躯干坐标 Z=0.16 m，
后表面贴合训练时标定的胸前平面 X=0.0836271 m。
箱体只改变相机深度和显示，不产生质量、碰撞或额外接触力。
遮挡深度使用相机射线与三维箱体的交点，并保留更近的场景物体。
遮挡先作用于原始 36×64 深度，再进入控制器的裁剪、滤波、延迟和历史处理。
切换后历史中仍会暂留之前的画面，这是策略本身的时间历史。

```bash
# 定时出现并消失：仿真时间第 20 秒出现，持续 5 秒
# 将这些参数添加到上述仿真命令
--chest-box --box-start 20 --box-duration 5

# 改尺寸和离胸距离（单位米）
--chest-box --box-width 0.28 --box-height 0.18 --box-gap 0.02
```

计时基于 MuJoCo 仿真时间，而非策略启动时间；V 手动切换后覆盖自动定时。
用 `Measured` 检查近距离遮挡，用 `Damage probability` 和 `Restored (policy)`
观察模型是否识别并重建。虚拟 box 不会自动向重建预览提供无遮挡参考，
因此实时模式仍不报告真实重建误差。

几何实现对齐训练代码的 `instinct_rl/utils/depth_occlusion.py::VirtualChestBox`。
在本机相机射线上核对了相同箱体的命中掩码和深度，最大差约 `4.3e-8 m`。
无需训练环境即可运行的测试：

```bash
/home/wsy/miniconda3/envs/booster/bin/python -m unittest discover \
  -s tests -p test_virtual_chest_box.py -v
```

## 不启动仿真或机器人的测试

```bash
./t1 depth_recovery reconstruct --demo --no-window --output logs/recovery-demo
```

此命令使用合成深度和固定站立本体输入，中间三分之一时间加入矩形空洞。
这是验证重建链路的 smoke test，不能作为真实地形上的重建质量结论。
有参考图时显示第五列 **Clean reference**，并报告全图和损坏区域的输入/融合重建 MAE、RMSE。
损坏区域定义为输入与参考的绝对差大于 0.01；参考中不在 0～1 的像素视为无效。

自备完整测试序列时使用 `--input sequence.npz`，不接受只有深度而缺少本体信息的录像：

| NPZ 字段 | 含义 |
| --- | --- |
| `observations [T,5376]` | 必需；与策略完全一致的本体和深度历史，按时间顺序 |
| `posteriors [T,256]` | 可选；对应每一帧更新后的循环状态，用于准确解码录制结果 |
| `resets [T]` | 可选；不提供 posterior 时，在标记为真的帧推理前清零状态，默认仅首帧清零 |
| `clean_depth [T,18,32]` | 可选；与输入最新深度帧相同延迟、裁剪和归一化的干净参考 |

未提供 posterior 时，程序从零循环状态按顺序运行 actor，再独立解码。
如果修改观测做反事实遮挡测试，应删除已有 `posteriors`，让模型重新估计状态；
同时维护正确的深度历史和复位标记。固定记录动作的离线回放不等同于闭环运动测试。

## 导出与验证

```bash
/home/wsy/miniconda3/envs/instinctlab/bin/python apps/world_model/export_policy.py \
  /home/wsy/rl/InstinctLab/logs/instinct_rl/t1_parkour_depth_recovery/20261124_212041 \
  --instinct-root /home/wsy/rl/InstinctLab --output-app apps/depth_recovery

/home/wsy/miniconda3/envs/instinctlab/bin/python -m unittest discover \
  -s apps/depth_recovery/tests -v
```

`actor.onnx` 包含重建及动作路径；`recovery.onnx` 单独导出相同的解码、损坏概率及融合操作。
导出时严格加载 checkpoint，并对 40 步序列（包含 blackout 和状态复位）核对 PyTorch/ONNX。
动作、循环状态、重建输出的最大绝对误差分别约 `2.38e-6`、`7.84e-6`、`1.16e-5`。
测试额外核对 C++ 实际循环状态、UDP 协议、状态复位及误差掩码。
哈希和模型来源见 `apps/depth_recovery/config/export_metadata.json`。
