#!/usr/bin/env python3
"""Single serial owner: Twist -> wheel RPM, encoder STATE -> Odometry/TF."""
import math
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
import serial
from tf2_ros import TransformBroadcaster

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "odometry"))
from encoder_odom import EncoderOdometry, parse_feedback
from wheel_odometry import diagonal
from bridge_control import BridgeController, Fault


class Display:
    def __init__(self, logger):
        self.logger = logger

    def put(self, line):
        if not line.startswith("RX STATE"):
            self.logger.info(line)


class BaseBridge(Node):
    def __init__(self):
        super().__init__("base_bridge")
        defaults = dict(port="/dev/ttyACM0", wheel_diameter=0.0674,
                        wheel_separation=0.110, left_counts_per_rev=367.5,
                        right_counts_per_rev=367.4, odom_frame="odom",
                        base_frame="base_link", publish_tf=True,
                        max_wheel_rpm=30.0, command_timeout=0.3)
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        param = lambda name: self.get_parameter(name).value
        self.model = EncoderOdometry(param("wheel_diameter"), param("wheel_separation"),
                                     param("left_counts_per_rev"), param("right_counts_per_rev"))
        self.parent, self.child = param("odom_frame"), param("base_frame")
        if not self.parent or not self.child or self.parent == self.child:
            raise ValueError("Use distinct nonempty odom and base frames")
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.armed_pub = self.create_publisher(Bool, "/base/armed", 1)
        self.broadcaster = TransformBroadcaster(self) if param("publish_tf") else None
        self.port = self.control = None
        self.failure = None
        try:
            self.port = serial.Serial(param("port"), 115200, timeout=0,
                                      write_timeout=0.04, exclusive=True)
            self.control = BridgeController(
                self.port, Display(self.get_logger()), param("wheel_diameter"),
                param("wheel_separation"), param("max_wheel_rpm"), param("command_timeout"))
            self.control.synchronize()
            self.subscription = self.create_subscription(Twist, "/cmd_vel", self.command, 1)
            self.service = self.create_service(SetBool, "/base/enable", self.enable)
            self.timer = self.create_timer(0.02, self.poll)
            self.get_logger().info(
                "Connected; disarmed. /base/enable requests enable; /cmd_vel is Twist. "
                "Geometry is provisional; no obstacle avoidance.")
        except BaseException:
            self.close()
            raise

    def enable(self, request, response):
        try:
            self.control.check_health(time.monotonic())
            response.success = self.control.enable(request.data)
            response.message = ("Request queued; check /base/armed for firmware confirmation."
                                if response.success else "Not ready: wait for disarmed stationary STATE.")
        except Exception as exc:
            response.success, response.message = False, str(exc)
            self.fail(str(exc))
        return response

    def command(self, message):
        try:
            components = (message.linear.x, message.linear.y, message.linear.z,
                          message.angular.x, message.angular.y, message.angular.z)
            if not all(math.isfinite(v) for v in components):
                raise Fault("Nonfinite cmd_vel")
            if any(v != 0 for v in (message.linear.y, message.linear.z,
                                    message.angular.x, message.angular.y)):
                raise Fault("Differential drive supports only linear.x and angular.z")
            self.control.velocity(message.linear.x, message.angular.z)
        except Exception as exc:
            self.fail(str(exc))

    def poll(self):
        try:
            # Check deadlines before reading: delayed replies must not hide a stall.
            self.control.check_health(time.monotonic())
            self.control.rx.extend(self.port.read(4096))
            if len(self.control.rx) > 8192:
                raise Fault("Serial buffer overflow")
            while b"\n" in self.control.rx:
                raw, _, self.control.rx = self.control.rx.partition(b"\n")
                if len(raw) > 512:
                    raise Fault("Oversized serial line")
                line = raw.rstrip(b"\r").decode("ascii", errors="strict")
                self.control.receive(line)
                if line.startswith("STATE "):
                    feedback = parse_feedback(line)
                    outcome = self.model.update(feedback)
                    if outcome == "rebased":
                        raise Fault("Device time reset/gap; restart bridge explicitly")
                    if outcome != "duplicate":
                        self.publish_odometry()
                    self.armed_pub.publish(Bool(data=feedback.armed))
            if len(self.control.rx) > 512:
                raise Fault("Oversized serial line")
            self.control.heartbeat()
        except Exception as exc:
            self.fail(str(exc))

    def publish_odometry(self):
        model = self.model
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id, msg.child_frame_id = self.parent, self.child
        msg.pose.pose.position.x, msg.pose.pose.position.y = model.x, model.y
        msg.pose.pose.orientation.z = math.sin(model.yaw / 2)
        msg.pose.pose.orientation.w = math.cos(model.yaw / 2)
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = model.linear, model.angular
        # Uncalibrated placeholders; host-receipt timestamp, not synchronized MCU time.
        msg.pose.covariance = diagonal([0.05, 0.05, 1e6, 1e6, 1e6, 0.2])
        msg.twist.covariance = diagonal([0.05, 1e6, 1e6, 1e6, 1e6, 0.2])
        self.odom_pub.publish(msg)
        if self.broadcaster:
            tf = TransformStamped()
            tf.header, tf.child_frame_id = msg.header, self.child
            tf.transform.translation.x, tf.transform.translation.y = model.x, model.y
            tf.transform.rotation = msg.pose.pose.orientation
            self.broadcaster.sendTransform(tf)

    def fail(self, reason):
        if self.failure:
            return
        self.failure = reason
        self.get_logger().error("Bridge stopped: " + reason)
        self.close()
        if hasattr(self, "timer"):
            self.timer.cancel()
        rclpy.try_shutdown()

    def close(self):
        if self.port and self.port.is_open:
            # Each attempt is independent; the MCU watchdog is the final fallback.
            for command in (b"\nSTOP\n", b"\nDISARM\n"):
                try:
                    if self.port.write(command) != len(command):
                        self.get_logger().error("Partial shutdown serial write")
                except Exception as exc:
                    self.get_logger().error("Shutdown request failed: " + str(exc))
            self.port.close()


def main():
    rclpy.init()
    node, status = None, 0
    try:
        node = BaseBridge()
        rclpy.spin(node)
        status = int(bool(node.failure))
    except (KeyboardInterrupt, ExternalShutdownException):
        status = int(bool(node and node.failure))
    except Exception as exc:
        print("Base bridge stopped:", exc)
        status = 1
    finally:
        if node:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return status


if __name__ == "__main__":
    raise SystemExit(main())
