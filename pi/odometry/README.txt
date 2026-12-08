ENCODER ODOMETRY - FIRST ROS 2 FEEDBACK-ONLY NODE
================================================
Prepared 2026-12-08. No ESP32 firmware change, Arduino compile or upload.
Local pure-Python calculations/parser: 12 tests passed. ROS 2 and actual encoder USB telemetry have now been tested on the Pi.
Manual ground-test calibration is preliminary; powered driving integration
and independent TF verification remain pending.

Purpose: decode the existing STATE telemetry and publish /odom (nav_msgs/
Odometry) and optional odom -> base_link TF. It does NOT implement /cmd_vel,
WASD, SLAM, obstacle avoidance or a serial controller for powered driving.
It sends DISARM at connection/exit, never ARM or V motion commands.

FILES
wheel_odometry.py   ROS 2 node; requires ROS 2 Jazzy environment + pyserial.
encoder_odom.py     Parser and differential-drive calculation library.
test_encoder_odom.py  Local unit tests, no ROS installation required.

REPOSITORY WORKFLOW
On the Pi, git pull in your clone and run commands from the repository root.
The Pi uses pi/; firmware/ is used only when uploading the ESP32.

FIRST START (Pi terminal)
1. Exit wasd.py using q, and close any Arduino serial monitor. The node
   must have exclusive ownership of the native USB serial port.
2. Disconnect motor battery. Keep Pi power and ESP32 USB connected.
3. Run:

source /opt/ros/jazzy/setup.bash
python3 pi/odometry/wheel_odometry.py --ros-args -p port:=/dev/ttyACM0

Use the actual native USB port if different. After about 2 seconds expect:
Disarmed. Waiting for encoder STATE; /odom uses provisional geometry.
x=0.000 m y=0.000 m yaw=0.0 deg | Left=... Right=...

If a Python module is missing, install the required packages on the Pi:
sudo apt install python3-serial ros-jazzy-rclpy ros-jazzy-nav-msgs ros-jazzy-geometry-msgs ros-jazzy-tf2-ros-py

SECOND SSH TERMINAL (keep node running in first terminal)
source /opt/ros/jazzy/setup.bash
ros2 topic hz /odom

Expect approximately the existing firmware STATE rate, about 5 Hz.
Ctrl+C exits frequency measurement only. Inspect pose:
ros2 topic echo /odom --once --field pose.pose

TF inspection, if tf2_ros tools are installed:
ros2 run tf2_ros tf2_echo odom base_link

MANUAL WHEEL TEST, AFTER STARTUP IS VERIFIED
Encoders need electrical power to count. With the motor battery disconnected,
this node may receive stable counts but cannot prove encoder sensing works.
Do not interpret unchanged counts from unpowered encoders as a successful
manual rotation test.

Raise BOTH drive wheels securely. With the node showing disarmed status and
zero targets, connect the driver's motor battery to power the encoders.
The wheels should remain still. Never press e or start a second controller.
Turn the wheels slowly by hand; the node prints counts and estimated pose.
Turning just one wheel changes both heading and position. Turning both by
equal forward distances should mainly increase x while maintaining heading.
Do not claim actual chassis movement while its wheels are raised: this is
only an encoder-to-ROS pipeline test. Disconnect motor power if it moves
without a command, and investigate before continuing.

Geometry (provisional): diameter=0.066 m, centre separation=0.119 m,
left scale=367.5 counts/rev, right scale=367.4 counts/rev. The counts depend
on A-RISING-only decoding. Changing decoder edges requires a different scale.

Optional parameter example:
python3 pi/odometry/wheel_odometry.py --ros-args -p port:=/dev/ttyACM0 -p wheel_separation:=0.119 -p publish_tf:=false

Parameters: port, wheel_diameter, wheel_separation, left_counts_per_rev,
right_counts_per_rev, odom_frame, base_frame, publish_tf.
The geometry YAML from the project is NOT automatically loaded by this node;
defaults mirror it, and ROS command-line parameters override defaults.

DATA AND LIMITS
- First STATE establishes count baseline at x=y=yaw=0. Existing nonzero
  counts do not cause a position jump. Restarting this ROS node resets pose.
- Exact constant-curvature arc integration for each pair of count increments.
- Positive x forward; positive yaw left; initial body orientation defines
  odom axes. base_link is an experimental planar axle-midpoint body frame.
  Confirm body origin/height and sensor offsets before integrating navigation.
- Velocities use differences in firmware milliseconds, including wrap handling.
- ROS messages/TF are stamped on host receipt; clocks are NOT synchronized.
  This is not yet a latency-calibrated navigation pipeline.
- Reset/long device time jumps rebase counts and warn, retaining pose.
- No data for 1 second causes error and stops publishing; no fake zero data
  are published to conceal the loss. No auto-reconnect is implemented.
- Unexpected arming, fault, boot or malformed state stops the experiment.
- Covariances are explicitly uncalibrated placeholders, not accuracy evidence.
- No wheel slip correction, IMU fusion or sensor-fixed transforms.
- Do not run another /odom or identical odom->base_link TF publisher.
- STBY remains tied high. This is not a hardware emergency stop and does
  not guarantee motor disable during firmware reset/hang.

EXIT
Ctrl+C in the node terminal. It requests DISARM and releases the serial port.
Then disconnect motor power. Only afterward restart the normal controller
when ready to perform its own arming/drive process.

RUN LOCAL MATH TESTS
python3 -B -m unittest discover -s pi/odometry -v

References:
https://docs.nav2.org/jazzy/configuration_and_development/first_time_robot_setup_guide/odom/setup_odom_gz/
https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Tf2/Writing-A-Tf2-Broadcaster-Py.html

PRELIMINARY CALIBRATION UPDATE, 2026-12-08
Effective diameter 0.0674 m and separation 0.110 m have been selected as
trial values from manual measurements. A left 90 degree verification read
85.8 degrees; residual error remains. See calibration_2026-12-08.md.
Load explicitly with:
python3 pi/odometry/wheel_odometry.py --ros-args --params-file pi/config/wheel_odometry.yaml
This does not change source defaults or ESP32 firmware.
