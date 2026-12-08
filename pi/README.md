# Raspberry Pi

- `teleop/`：终端 WASD 遥控，依赖 pyserial。
- `odometry/`：ROS 2 反馈专用里程计、计算库、测试和标定记录。
- `config/`：几何参数与 ROS 2 参数文件。
- `tests/`：遥控启动同步模拟测试。

运行命令见 [启动指南](../docs/bringup.md)。`sllidar_ros2` 当前单独安装在 Pi 的 `~/ros2_ws`；第三方驱动源码未复制进此仓库。SSH 扫描转发程序待补充。

- `base/`：统一运动与反馈的 ROS 2 底盘桥接初版，见 [启动说明](../docs/base-bridge.md)，尚待硬件验证。
