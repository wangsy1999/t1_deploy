# SuperMimic 动作仿真

## 在 Booster MuJoCo 中执行

从 `t1_deploy` 根目录启动共享模拟器与 SuperMimic 控制入口。下面以平地为例。

```bash
# 终端 1
/home/wsy/miniconda3/envs/booster/bin/python apps/simulation/sim.py \
  --mujoco-root /home/wsy/rl/booster_mujoco --terrain flat

# 终端 2
./t1 supermimic sim
```

在控制器终端照常按 `9 → P → 等待复位完成 → R`。机器人站稳后，在控制器终端按 **F** 执行动作。默认是下蹲、匍匐、起身。按 **[** 或 **]** 选择其他动作，终端也识别中文括号 **【】**。控制器终端会显示所选动作名称。DWaQ 的 **A/D** 控制左右横移。

如果 MuJoCo 的虚拟吊绳还开着，在仿真窗口按 **9** 松开吊绳。DWaQ 负责站立和行走，SuperMimic 从机器人当前姿态执行所选动作，到达动作末帧后交回 DWaQ。动作中按 **P** 取消并复位。

控制器通过 Booster DDS 接收状态并下发目标，使用普通 G1 29 自由度模拟器即可。两个进程使用相同 DDS 域，默认是 1。控制器终端会显示 `SuperMimic ready`。平地适合验证完整的匍匐动作。

## 独立动作预览

从 `t1_deploy` 根目录运行。命令会直接打开原生 MuJoCo 场景，动作结束后自动从头播放。

```bash
./t1 supermimic list
./t1 supermimic preview stand_crawl_stand
./t1 supermimic preview fallAndGetUp3_subject1
./t1 supermimic check stand_crawl_stand
```

`list` 显示可选动作，`check` 在无窗口模式下运行一次并输出跟踪得分。省略动作名时使用 `stand_crawl_stand`。每个动作从参考轨迹的首帧开始，策略以 50 Hz 根据 MuJoCo 状态和参考轨迹生成关节目标。

在 MuJoCo 窗口中按 **[** 或 **]** 切换到上一个或下一个动作，按 **C** 直接切到下蹲、匍匐、起身。窗口显示当前动作编号和名称。切换时重置仿真姿态和策略历史，从所选参考轨迹的首帧开始。

40 条 LAFAN1 训练轨迹使用 `logs/lafan1_main/ckpt_020000.pt` 导出的策略。下蹲、匍匐、起身轨迹使用适配手部碰撞的 `logs/stand_crawl_stand_hands/ckpt_020700.pt`。两个 ONNX 文件及其校验记录位于 `apps/supermimic/models`。

动作 CSV、G1 场景及跟踪代码取自相邻的 `supermimic_vibed` 目录。可以用 `--source-root /path/to/supermimic_vibed` 指定其他位置。运行环境需要 Python、PyTorch、NumPy、MuJoCo 和 ONNX Runtime。启动脚本优先使用本机 `instinctlab` 环境，也可通过 `T1_SUPERMIMIC_PYTHON` 指定解释器。

重新导出需要额外安装 ONNX，然后运行：

```bash
python apps/supermimic/export_policy.py /path/to/supermimic_vibed
```

上游代码的 MIT 许可证见 [LICENSE.SuperMimic](../apps/supermimic/LICENSE.SuperMimic)。
