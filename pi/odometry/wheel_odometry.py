#!/usr/bin/env python3
"""Feedback-only ROS 2 odometry experiment; never ARM or command motion.

Owns the serial port exclusively. Sends only DISARM at startup and shutdown.
First validation: motor battery disconnected, encoders powered, turn by hand.
"""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
import serial

from encoder_odom import EncoderOdometry, parse_feedback


def diagonal(values):
    result = [0.0] * 36
    for i, value in enumerate(values):
        result[i * 7] = float(value)
    return result


class WheelOdometryNode(Node):
    def __init__(self):
        super().__init__("wheel_odometry")
        defaults = {
            "port": "/dev/ttyACM0",
            "wheel_diameter": 0.066,
            "wheel_separation": 0.119,
            "left_counts_per_rev": 367.5,
            "right_counts_per_rev": 367.4,
            "odom_frame": "odom",
            "base_frame": "base_link",
            "publish_tf": True,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        parameter = lambda name: self.get_parameter(name).value
        self.model = EncoderOdometry(
            float(parameter("wheel_diameter")), float(parameter("wheel_separation")),
            float(parameter("left_counts_per_rev")), float(parameter("right_counts_per_rev")),
        )
        self.parent = str(parameter("odom_frame"))
        self.child = str(parameter("base_frame"))
        if not self.parent or not self.child or self.parent == self.child:
            raise ValueError("Use distinct, nonempty odom and base frames")
        self.publisher = self.create_publisher(Odometry, "/odom", 10)
        self.broadcaster = TransformBroadcaster(self) if parameter("publish_tf") else None
        self.port = None
        self.failure = None
        self.timer = None
        self.buffer = bytearray()
        self.synced = False
        self.ignored = 0
        self.last_report = 0.0
        try:
            self.port = serial.Serial(str(parameter("port")), 115200, timeout=0,
                                      write_timeout=0.1, exclusive=True)
            self.get_logger().info("Opening native USB; waiting 2 seconds. No motion commands.")
            time.sleep(2)
            self.port.reset_input_buffer()
            self.disarm()
            self.sync_deadline = time.monotonic() + 2.0
            self.last_state = time.monotonic()
            self.timer = self.create_timer(0.02, self.poll)
        except BaseException:
            if self.port:
                self.port.close()
            raise

    def disarm(self):
        message = b"\nDISARM\n"
        if self.port.write(message) != len(message):
            raise RuntimeError("Partial DISARM write")

    def fail(self, reason):
        self.failure = reason
        self.get_logger().error(reason)
        if self.timer:
            self.timer.cancel()
        rclpy.try_shutdown()

    def poll(self):
        try:
            now = time.monotonic()
            if not self.synced and now > self.sync_deadline:
                raise RuntimeError("Missing ACK DISARM; check native USB/firmware")
            if self.synced and now - self.last_state > 1.0:
                raise RuntimeError("No STATE for 1 second; stopping publication, not inventing zero speed")
            self.buffer.extend(self.port.read(4096))
            if len(self.buffer) > 8192:
                raise RuntimeError("Serial buffer overflow")
            while b"\n" in self.buffer:
                raw, _, self.buffer = self.buffer.partition(b"\n")
                if len(raw) > 512:
                    raise RuntimeError("Oversized serial line")
                line = raw.rstrip(b"\r").decode("ascii", errors="strict")
                if not self.synced:
                    if line == "ACK DISARM":
                        self.synced = True
                        self.last_state = time.monotonic()
                        self.get_logger().info("Disarmed. Waiting for encoder STATE; /odom uses provisional geometry.")
                    elif self.ignored < 3:
                        self.get_logger().info("Startup message before disarm ACK: " + repr(line))
                        self.ignored += 1
                    continue
                if not line:
                    continue
                if line.startswith(("FAULT", "ERR", "READY", "ACK")):
                    raise RuntimeError("Unexpected device event after sync: " + line)
                feedback = parse_feedback(line)
                if feedback.armed or feedback.left_target != 0 or feedback.right_target != 0:
                    self.disarm()
                    raise RuntimeError("Feedback-only mode requires disarmed, zero-target firmware")
                self.last_state = time.monotonic()
                outcome = self.model.update(feedback)
                if outcome == "duplicate":
                    continue
                if outcome == "rebased":
                    self.get_logger().warning("Device time reset/long gap: count baseline replaced; pose retained")
                self.publish_odometry()
                if self.last_state - self.last_report >= 1.0:
                    self.get_logger().info(
                        f"x={self.model.x:.3f} m y={self.model.y:.3f} m "
                        f"yaw={math.degrees(self.model.yaw):.1f} deg | "
                        f"Left={feedback.left_count} Right={feedback.right_count}")
                    self.last_report = self.last_state
        except (serial.SerialException, OSError, ValueError, RuntimeError) as exc:
            self.fail(str(exc))

    def publish_odometry(self):
        model = self.model
        message = Odometry()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.parent
        message.child_frame_id = self.child
        message.pose.pose.position.x = model.x
        message.pose.pose.position.y = model.y
        message.pose.pose.orientation.z = math.sin(model.yaw / 2)
        message.pose.pose.orientation.w = math.cos(model.yaw / 2)
        message.twist.twist.linear.x = model.linear
        message.twist.twist.angular.z = model.angular
        # Explicit, uncalibrated placeholders, NOT an accuracy claim.
        message.pose.covariance = diagonal([0.05, 0.05, 1e6, 1e6, 1e6, 0.2])
        message.twist.covariance = diagonal([0.05, 1e6, 1e6, 1e6, 1e6, 0.2])
        self.publisher.publish(message)
        if self.broadcaster:
            transform = TransformStamped()
            transform.header = message.header
            transform.child_frame_id = self.child
            transform.transform.translation.x = model.x
            transform.transform.translation.y = model.y
            transform.transform.rotation = message.pose.pose.orientation
            self.broadcaster.sendTransform(transform)

    def close(self):
        if self.port and self.port.is_open:
            try:
                self.disarm()
            except (serial.SerialException, OSError, RuntimeError):
                pass
            self.port.close()


def main():
    rclpy.init()
    node = None
    status = 0
    try:
        node = WheelOdometryNode()
        rclpy.spin(node)
        status = int(bool(node.failure))
    except (KeyboardInterrupt, ExternalShutdownException):
        status = int(bool(node and node.failure))
    except Exception as exc:
        print(f"Odometry stopped: {exc}")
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
