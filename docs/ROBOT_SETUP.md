# 一键配置 Booster T1 机器人（x86_64 运控板 & ARM64 感知板）

同时适配两类板载电脑：
- **T1 标准版运控板（`master` / Linux `x86_64` `PREEMPT_RT`）**：官方推荐部署纯本体低层 RL 策略（如 `dwaq`），默认采用轻量 C++ 构建（跳过 RealSense 与相机 Python 虚拟环境，避免在实时运控板上编译额外依赖）。
- **T1 感知板 / 基础单板（Jetson Orin / Linux `aarch64`）**：默认启用 RealSense 原生 SDK 与相机 Python 依赖。

脚本不执行自动 SSH/SCP/rsync，不启动运动控制，不修改系统时间或系统 glibc。

## 使用

1. 将项目与 `booster_robotics_sdk`（或提前安装至 `/usr/local`）复制到目标板。
2. 在项目根目录执行：

```bash
bash scripts/setup_robot.sh --booster-sdk /path/to/booster_robotics_sdk
```

> 若目标板尚未安装 `booster_robotics_sdk` 配套的 `libfastrtps` / `libfastcdr`（通常在 `/usr/local/lib`），先在 `booster_robotics_sdk` 目录执行一次 `sudo bash install.sh` 再运行上面的命令。

依赖默认保存在 `~/.local/share/t1-deploy/<arch>/`（`x86_64` 或 `aarch64`），下载缓存保存在 `~/.cache/t1-deploy/robot-<x86_64|arm64>/`（可通过 `T1_DEPS_DIR`、`T1_CACHE_DIR` 覆盖）。
可用环境变量 `T1_GITHUB_MIRROR`、`T1_PIP_INDEX_URL` 指定镜像源。

常用参数：
- `--booster-sdk DIR`：指定 `booster_robotics_sdk` 路径（未指定时自动搜索同级 `../booster_robotics_sdk`、`../booster_robotics_sdk_main`、`~/.local/share/t1-deploy/<arch>/booster-robotics-sdk`、`/usr/local`，仍缺失时自动下载）
- `--deps-only`：仅准备依赖，不编译
- `--no-system-deps`：不调用 `apt-get`
- `--offline`：禁用下载和 `apt-get`
- `--with-realsense` / `--no-realsense`：显式开关 RealSense 编译（`x86_64` 默认关闭，`aarch64` 默认开启）
- `--verify-camera`：编译后运行 `t1_camera_check` 检查 RealSense 深度流

## 安装后运行

```bash
cd install
./t1 interfaces            # 确认实际网卡名与 IP（运控板常见 192.168.10.101，感知板常见 192.168.10.102）
./t1 dwaq check            # 离线推理检查
./t1 read-only <实际网卡>   # 只读验 rt/low_state，不接管电机
./t1 dwaq real <实际网卡>   # 默认空跑，确认安全后按 Start/9 接管
```

> 网页监控 `./t1 monitor <网卡> 0.0.0.0 8765` 建议在**感知板或外部开发机**运行，尽量不要在 `PREEMPT_RT` 运控板上增加非实时 HTTP/Python 负载。
