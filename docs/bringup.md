# 启动与调试

## 1. 底盘固件编译与上传

在树莓派上进入仓库根目录。先退出遥控程序/串口监视器，断开电机电源；树莓派和 ESP32 USB 保持供电。

```bash
"$HOME/.local/bin/arduino-cli" board list
ls -l /dev/serial/by-id/
"$HOME/.local/bin/arduino-cli" compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc firmware/wasd_control
```

只有编译成功才执行上传，端口用实际识别到的原生 USB 端口：

```bash
"$HOME/.local/bin/arduino-cli" upload -p /dev/ttyACM0 --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc firmware/wasd_control
```

上传通常会自动复位，不必每次断电或按 RST。若手动按住 BOOT 配合 RST 进入下载模式，上传结束后按一次 RST，不按 BOOT，再启动程序。首次硬件测试将驱动轮架空。

## 2. 遥控

Python 依赖可在树莓派上使用 `sudo apt install python3-serial` 安装一次；也提供 requirements.txt 供独立虚拟环境使用。

```bash
python3 pi/teleop/wasd.py --port /dev/ttyACM0 --log wasd_telemetry.log
```

不与其他进程共用串口。待通信健康、轮子静止后，接电机电源并按 e。w/s 前后，a/d 原地左右转，空格停止，q 退出。不需要回车。松键不保证立即停车；单个方向键事件允许约两秒运动。先停止、等轮子停稳，再换方向。

**启动同步修复：** 历史设备测试在启动时返回 `FAULT invalid command`。修复仅涉及 Python，替换该文件不需要重新上传固件。先保持电机电源断开，等待约 2 秒同步和明确的 disarmed STATE，再尝试启用零速度。保存协议日志。2026-12-08 用户已确认修复后启动、启用静止状态正常，并反馈运动控制已测过；完整断线/复位故障回归仍未验收。

## 3. ROS 2 环境

在每个新的 Bash 终端加载：

```bash
source /opt/ros/jazzy/setup.bash
```

设备已有传感器工作空间时，再加载其实际路径；本项目原设备使用 `~/ros2_ws`，不是本仓库自带的 colcon 工作空间：

```bash
source ~/ros2_ws/install/setup.bash
```

确认驱动：

```bash
ros2 pkg list | grep -Ei 'sllidar|rplidar|usb_cam'
```

## 4. 摄像头与雷达

两个驱动分别在不同终端运行；当前测试保持电机电源断开。

摄像头：

```bash
ros2 run usb_cam usb_cam_node_exe --ros-args \
  -p video_device:=/dev/video0 \
  -p image_width:=640 \
  -p image_height:=480 \
  -p framerate:=15.0
```

RPLIDAR A1：

```bash
ros2 launch sllidar_ros2 sllidar_a1_launch.py \
  serial_port:=/dev/ttyUSB0 \
  serial_baudrate:=115200
```

另一终端检查 `ros2 topic hz /image_raw` 和 `ros2 topic hz /scan`，每项观察一段时间后 Ctrl+C 停止测速，不关闭驱动。

相机标定文件缺失不妨碍原始图像读取，但不表示 camera_info 已有效标定。终端的图像帧率也不等于画面质量、颜色和延迟均已验证。

## 5. 供电检查

```bash
sudo vcgencmd get_throttled
```

`0x50000` 是本次启动曾发生欠压和限频、当前对应状态位已清除；不是“从未欠压”。以实际负载下的持续监测为准，读取一次结果不能证明整个系统稳定。没有安装 vcgencmd 的系统应先查平台支持，不盲目套用其他系统的安装包。

## 6. 日常退出

空格停止 → 确认轮子停稳 → q 退出遥控 → 断开电机电源。若需拔掉树莓派电源，先执行 `sudo shutdown -h now` 并等待关机。单纯退出串口监视器不能视为向电机发送停止指令。

## 7. 编码器里程计（反馈专用）

从仓库根目录运行，先退出 WASD 和其他串口程序：

```bash
source /opt/ros/jazzy/setup.bash
python3 pi/odometry/wheel_odometry.py --ros-args --params-file pi/config/wheel_odometry.yaml
```

此节点只读取反馈并发送 DISARM，不发送运动命令，不能与 WASD 同时占用 ESP32 串口。当前试用有效轮径 67.4 mm、轮距 110 mm；必须加载上述参数文件，源码默认值仍为 66 mm / 119 mm。详见 [标定记录](../pi/odometry/calibration_2026-12-08.md)。
