# ROS 2 Indoor Mobile Robot

基于 Raspberry Pi、ESP32-S3 和 WHEELTEC R3X 差速底盘的室内移动机器人。一个 Git 仓库保存三个设备的代码，各设备只运行自己的程序。

| 设备 | 内容 | 目录 |
|---|---|---|
| ESP32-S3 | 双轮 PI 电机控制与编码器反馈固件 | `firmware/` |
| Raspberry Pi | WASD 遥控、ROS 2 里程计、传感器启动配置 | `pi/` |
| Mac | 计划中的 Matplotlib 雷达查看器，源码待补充 | `mac/` |
| 通用 | 接线、协议、启动、测试与开发记录 | `docs/` |

## 当前进度

- 双轮编码器、正反转和约 ±30 rpm PI 控制已初步验证。
- WASD 启动同步已修复；设备启动和启用静止状态已验证，用户反馈运动已测过。完整断线/复位回归仍待验收。
- ROS 2 Jazzy 摄像头 `/image_raw` 约 15.15 Hz、雷达 `/scan` 约 7.22 Hz，二者同时运行已验证。
- 反馈专用 `/odom` 已在 Pi 上运行，完成初步手推标定：有效轮径 67.4 mm、轮距 110 mm。左转 90° 验证读数 85.8°，仍有残差。
- 新增 ROS 2 运动命令桥接初版（模拟测试通过，等待树莓派/整车验证）；传感器固定 TF、SLAM、定位和自主导航尚未完成。

## 目录

```text
firmware/wasd_control/       ESP32 Arduino 固件
pi/base/                    ROS 2 运动与里程计串口桥接初版
pi/teleop/                  WASD Python 程序
pi/odometry/                反馈专用里程计与标定记录
pi/config/                  试用几何与 ROS 参数
pi/tests/                   启动同步模拟测试
mac/                        Mac 查看器位置（待补充源码）
docs/                       硬件、串口协议、启动与测试说明
```

## 启动与控制

在树莓派仓库根目录：

```bash
python3 pi/teleop/wasd.py --port /dev/ttyACM0 --log wasd_telemetry.log
```

`e` 启用；`w/s` 前后；`a/d` 原地左右转；空格或 `x` 停止；`q` 退出。方向键事件允许最多约两秒运动，键盘重复可以延长；松键不会立即停车。上传/复位前断开电机电源：STBY 当前接驱动板 3V3。

反馈专用里程计与遥控互斥使用串口：

```bash
source /opt/ros/jazzy/setup.bash
python3 pi/odometry/wheel_odometry.py --ros-args --params-file pi/config/wheel_odometry.yaml
```

依赖、固件编译上传及传感器命令见 [启动指南](docs/bringup.md)。[硬件接线](docs/hardware.md) · [串口协议](docs/protocol.md) · [测试记录](docs/validation.md) · [标定记录](pi/odometry/calibration_2026-12-08.md) · [后续计划](docs/roadmap.md)。

## 雷达数据链路

Pi 上一个驱动独占 USB 雷达并发布 `/scan`，多个 ROS 订阅者可以同时使用数据。计划加入 Pi 订阅转发程序，经 SSH 传输到 Mac Matplotlib 查看器，Mac 无需安装 ROS。当前仓库尚未包含这两段源码；第三方 `sllidar_ros2` 使用 Pi 现有工作空间安装。

## 开发流程

Mac 编辑 → commit / push → Pi 在自己的克隆中 `git pull` → 重启相关程序，或按需编译上传固件。克隆和拉取本身不会安装依赖、启动程序或刷写 ESP32。

本地计算/协议测试（不需要 ROS 或真实电机）：

```bash
python3 -B -m unittest discover -s pi/tests -v
python3 -B -m unittest discover -s pi/odometry -v
```

本仓库尚未指定开源许可证。

ROS 2 底盘桥接初版的同步、启动与低速测试见 [首次启动说明](docs/base-bridge.md)。它替代独立 WASD/里程计的串口占用，不能与它们同时运行。
