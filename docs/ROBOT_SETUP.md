# 一键配置 Booster T1 机器人（ARM64）

适用 Booster T1 板载开发电脑（Linux ARM64/aarch64）。不执行自动 SSH/SCP/rsync，不启动运动控制，不修改系统时间或系统 glibc。

## 使用

1. 将项目与 `booster_robotics_sdk`（或提前安装至 `/usr/local`）复制到机器人。
2. 在项目根目录执行：

```bash
bash scripts/setup_robot.sh --booster-sdk /path/to/booster_robotics_sdk
```

依赖默认保存在 `~/.local/share/t1-deploy/aarch64/`，缓存保存在 `~/.cache/t1-deploy/robot-arm64/`（可通过 `T1_DEPS_DIR`、`T1_CACHE_DIR` 覆盖）。
可用环境变量 `T1_GITHUB_MIRROR`、`T1_PIP_INDEX_URL` 指定镜像源。

常用参数：
- `--deps-only`：仅安装依赖，不编译
- `--no-system-deps`：不调用 `apt-get`
- `--offline`：禁用下载和 `apt-get`
- `--verify-camera`：编译后运行 `t1_camera_check` 检查 RealSense 深度流

## 手动构建 C++

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DT1_REQUIRE_REALSENSE=ON \
  -DONNXRUNTIME_ROOT=/path/to/onnxruntime \
  -DBOOSTER_SDK_DIR=/path/to/booster_robotics_sdk \
  -DCMAKE_INSTALL_PREFIX="$PWD/install"
cmake --build build -j4
cmake --install build
```

## 安装后运行

```bash
cd install
./t1 monitor eth0 0.0.0.0 8765
# 另开终端
./t1 parkour real eth0
```
