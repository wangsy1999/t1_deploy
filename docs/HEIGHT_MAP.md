# 高程图 ONNX 推理（仅仿真）

模型来自 `/home/wsy/rl/InstinctLab/logs/instinct_rl/t1_parkour_height_map/20261116_105430_heightmap_no_shoe/model_30000.pt`，
选择编号最高的 checkpoint（iteration 30000）。`EncoderMoEActorCritic` 的高程编码器和四专家动作网络
合并导出到 `apps/height_map/models/actor.onnx`，不包含 critic 或训练头。
SHA256、观测布局和导出误差记录在 `apps/height_map/config/export_metadata.json`。

## 使用

模型通过现有 `t1_parkour` C++ 可执行程序加载；`height_map` 是独立配置入口。
C++ 控制器复用现有推理线程、PD 目标、关节映射、键盘/F710、复位及停止流程。
运行推理不需要 Python、PyTorch 或训练仓库。仿真端只负责 MuJoCo 物理和地形采样。

```bash
cmake --build build -j4
./t1 height_map check

# 终端一：沿用公共仿真，选择高程观测，自动关闭深度采样和深度预览
/home/wsy/miniconda3/envs/booster/bin/python apps/simulation/sim.py \
  --mujoco-root /home/wsy/rl/booster_mujoco --height-map --domain 1 --terrain mixed

# 终端二：C++ 推理控制器，域号须一致
./t1 height_map sim --domain 1
```

使用现有 `9 → p → 等待复位完成 → r` 流程；`w/s` 调前向速度、`q/e` 转向、`x` 清零，空格/Ctrl+C 停止。
未按 `9` 时仍为空跑。可加 `--joystick /dev/input/js0` 使用现有 F710 流程。
速度范围为前向 `[0,1] m/s`、转向 `[-1,1] rad/s`，横移为零。
一次只运行一个控制器。地形选项与公共仿真一致。

也可直接运行：

```bash
./build/t1_parkour --check-policy --config apps/height_map/config/t1_height_map.json
./build/t1_parkour --sim --domain 1 --interface lo --config apps/height_map/config/t1_height_map.json
```

启动脚本拒绝实机模式；C++ 控制循环也在初始化 DDS 之前拒绝此策略的硬件模式、非正域号和非 `lo` 网卡。
模型和配置随 CMake 安装，安装后可用 `./t1 height_map check|sim`。公共仿真仍需从源码启动。

## 观测与动作

输入 `observations [1,1125]`，输出 `actions [1,29]`，float32：

- 本体观测依次为角速度 ×0.25、投影重力、速度指令、关节角减默认姿态、关节速度 ×0.05、上一步原始动作。
  每项存放 8 帧从旧到新的历史，共 768 维；首次用第一帧填满。
- 当前高程图为 357 点：范围 2.0×1.6 m，间隔 0.1 m，前偏移 0.5 m，随 `torso_link` 偏航角旋转。
  从躯干上方 20 m 向下采样，仅包括静态碰撞地形，排除机器人和视觉网格。
  IsaacLab `ordering=xy` 对应 17 行、21 列，X 变化最快。
- 高程值为 `torso_z - terrain_hit_z - 0.5`，裁剪至 `[-2,2]`；无命中为 -2。
  不注入训练噪声、随机扰动或额外延迟。
- 仿真观测通过独立本机共享内存 `height-map` 通道发布，帧头为 `G1HMP001`。
  32 字节帧头包含序号、仿真时间、关节指纹和元素数；数据为 29 q、29 dq、3 omega、3 gravity、1 height、357 scan。
  C++ 校验协议、尺寸、关节指纹、有限值、时序及新鲜度。
- 默认姿态、PD、动作缩放、armature 和力矩上限从保存的 `env.yaml` 提取。
  原始动作不裁剪，原始动作反馈保留；最终目标沿用公共部署的 ±5 rad 限幅。
  训练资产以 torso 为根，MuJoCo 资产以 pelvis 为根，沿用已有腰部三关节方向映射。
- 策略周期 20 ms。仿真在每个物理步执行 DDS 指令的 PD，按训练力矩上限裁剪；
  高程观测适配器设置训练 armature，去除资产附加关节阻尼和摩擦损耗。

训练使用 IsaacLab 隐式 PD，当前仿真使用 MuJoCo 显式力矩 PD；机器人碰撞形状、脚底和地形也有差异。
推理接入与物理复现的验证范围应分别看待。

## 导出与验证

```bash
/home/wsy/miniconda3/envs/instinctlab/bin/python apps/height_map/export_policy.py \
  /home/wsy/rl/InstinctLab/logs/instinct_rl/t1_parkour_height_map/20261116_105430_heightmap_no_shoe \
  --instinct-root /home/wsy/rl/InstinctLab
# 可选 --checkpoint model_30000.pt

/home/wsy/miniconda3/envs/instinctlab/bin/python -m unittest discover -s apps/height_map/tests -v
```

导出严格加载 checkpoint 并校验观测和扫描参数。64 组输入的 ONNX/PyTorch 最大动作误差为 `7.62939453125e-6`。
C++ 构建及 `height_map`、`parkour`、`world_model` 离线检查通过。
此前使用旧模型的 64 步含重置的 C++ 观测解码、历史、推理及动作转换与 Python 参考比较，最大目标角误差约 `4.91e-9`；深度协议帧会被高程通道拒绝。
Python 测试检查历史与重置、网格顺序与偏航、地形高度、机器人排除和实机入口拒绝。
同时检查公共启动器的高程分支、20 ms 发布周期和共享内存帧布局。
窗口交互和完整 DDS 仿真行走尚未验证，不声称整条赛道通关。
