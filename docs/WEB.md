# 网页关节监控（Booster T1 23DOF）

网页及 Python 后端均已收进本仓库。监控只订阅 Booster DDS，不发布 `rt/joint_ctrl`、不切换机器人模式，也不提供运动控制按钮。
它显示 23 个 Booster T1 关节的角度、速度、反馈力矩、温度、目标、误差和 Trunk IMU，以及最近 20 秒的曲线。

## 运行依赖

C++ 控制程序不依赖 Python。网页监控默认通过内置的只读 C++ 转发进程 `t1_monitor_bridge` 订阅 Booster FastDDS，**无需安装 `booster_robotics_sdk_python`**；仅需 Python 3.10+（深度预览额外需要 NumPy 与 OpenCV headless）。如未编译 `t1_monitor_bridge`，也会自动回退尝试 `booster_robotics_sdk_python`。

同时确保设置 `BOOSTER_FASTRTPS_DEFAULT_PROFILES_FILE`（通过 `./t1 monitor` 或 `joint_monitor.py` 启动时会自动加载仓库根目录的 `fastdds_profile.xml`）。

## 启动方式

```bash
# 仿真（DDS 域 1，网卡 lo）
python3 apps/monitor/joint_monitor.py --domain 1 --interface lo --host 127.0.0.1 --port 8765

# 实机（DDS 域 0）
./t1 monitor eth0 0.0.0.0 8765
```

打开 `http://127.0.0.1:8765/`（远程访问替换为运行机器 IP）。

## Policy 相机深度预览与录制

Parkour / Hybrid 控制器后台通过本机 UDP（默认 `127.0.0.1:9871`，环境变量 `T1_DEPTH_PREVIEW_PORT`）向 monitor 发送 64×36 深度预览副本。
- CSV 记录保存为 `~/logs/t1-monitor-*.csv`
- 深度无损数值保存为 `~/logs/t1-depth-*.t1depth`（可选同步编码 H.264 `.mp4`）

```bash
T1_DEPTH_PREVIEW_PORT=9872 ./t1 parkour sim --joystick /dev/input/js0
T1_DEPTH_PREVIEW_PORT=9872 python3 apps/monitor/joint_monitor.py --domain 1 --interface lo

python3 apps/monitor/depth_recording.py ~/logs/t1-depth-实际文件名.t1depth
python3 apps/monitor/depth_recording.py ~/logs/t1-depth-实际文件名.t1depth --export /tmp/depth.npz
```

无需 DDS 或机器人即可运行监控与录制单元测试：

```bash
python3 -m unittest discover -s tests -p 'test_*.py' -v
```
