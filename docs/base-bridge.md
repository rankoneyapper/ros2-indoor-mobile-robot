# ROS 2 底盘桥接：首次启动

此版本在 Mac 上通过协议/运动策略模拟测试；尚未在真实 ROS 2 和整车上验收。沿用原固件，无需重新上传 ESP32。只运行一个 ESP32 串口程序；先退出 WASD、反馈专用 wheel_odometry 和串口监视器。雷达与摄像头可继续运行。

## 1. 更新与启动（树莓派终端一）

```bash
cd ~/ros2-indoor-mobile-robot
git pull --ff-only
source /opt/ros/jazzy/setup.bash
python3 pi/base/base_bridge.py --ros-args --params-file pi/config/base_bridge.yaml
```

首次测试架空两驱动轮，先保持电机电源断开。若报缺少依赖，一次安装：

```bash
sudo apt install python3-serial ros-jazzy-rclpy ros-jazzy-nav-msgs ros-jazzy-geometry-msgs ros-jazzy-std-msgs ros-jazzy-std-srvs ros-jazzy-tf2-ros-py
```

启动后等待 `Connected; disarmed`，再在终端二检查：

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /base/armed --once
ros2 topic echo /odom --once --field pose.pose
```

预期 armed 为 false，初始位置 0，姿态 w=1。旧节点均应关闭，避免多个 /odom 或 odom→base_link 发布者。

## 2. 架空低速测试

确认解除使能、静止后接通电机电源；两轮应仍静止。终端二请求启用：

```bash
ros2 service call /base/enable std_srvs/srv/SetBool '{data: true}'
ros2 topic echo /base/armed --once
```

服务成功表示请求已入队，必须确认设备 STATE 的 armed=true；不会自动开始运动。随后单次发送低速前进（约 14 rpm）：

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.05}, angular: {z: 0.0}}'
```

两轮应短暂向前转，最后一条指令 0.3 秒后发出停车请求（不保证 0.3 秒内机械完全停止）。测量和确认实际行为后再进入地面测试。

明确停车和解除使能：

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
ros2 service call /base/enable std_srvs/srv/SetBool '{data: false}'
ros2 topic echo /base/armed --once
```

在运行节点的终端 Ctrl+C 退出也会尝试 STOP/DISARM；通信断开时主机不能保证请求送达，固件看门狗仍保留。STBY 固定接高，不构成硬件急停。

## 接口与限制

- `/cmd_vel`: geometry_msgs/Twist；只接受 linear.x（m/s）、angular.z（rad/s），其他分量须为 0。使用此类型的初版接口，不直接兼容要求 TwistStamped 的配置。
- `/base/enable`: std_srvs/SetBool；显式启用/解除使能。`/base/armed`: std_msgs/Bool，来自实际 STATE。
- `/odom`: nav_msgs/Odometry，约 5 Hz；可选发布 odom→base_link。
- 100 ms 串口心跳；主机严格验证 ACK/STATE，沿用 350 ms 固件看门狗。超时、设备重启、异常协议会退出，不自动恢复运动。
- 指令丢失 0.3 秒后 STOP；持续驾驶需持续发布，例如 10 Hz。零指令或方向反转会先停车，等待零速 STATE，再接受新指令，不缓存反向指令。
- 单轮限速 30 rpm，等比例缩放双轮目标以保留曲率；不涉及障碍物避让。
- Twist 无时间戳，当前节点不能识别上游网络延迟后才到达的旧指令；首次在受控、本地命令链路验证。只有一个运动指令发布者。
- 轮径 67.4 mm、轮距 110 mm 仍为试用值；协方差为占位值，时间戳使用主机接收时间，无传感器固定 TF。
- 本版本为直接 Python 脚本，无需 colcon 构建。
