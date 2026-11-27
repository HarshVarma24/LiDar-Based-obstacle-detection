#!/usr/bin/env python3
"""LiDAR obstacle detector for TurtleBot3 Burger (ROS 2 Jazzy, simulation).

Behaviour:
  - Drives forward at forward_speed.
  - STOPS when the nearest reading in the front sector < stop_distance.
  - RESUMES when the nearest reading > clear_distance (hysteresis gap).
  - WATCHDOG: stops the robot if /scan is silent for > scan_timeout seconds.
  - Publishes zero velocity on Ctrl+C before exiting.
"""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__('obstacle_detector')
        self.declare_parameter('stop_distance', 0.55)
        self.declare_parameter('clear_distance', 0.65)
        self.declare_parameter('forward_speed', 0.10)
        self.declare_parameter('sector_half_angle_deg', 15.0)
        self.declare_parameter('scan_timeout', 1.0)

        self.stop_distance = float(self.get_parameter('stop_distance').value)
        self.clear_distance = float(self.get_parameter('clear_distance').value)
        self.forward_speed = float(self.get_parameter('forward_speed').value)
        self.half_angle = float(self.get_parameter('sector_half_angle_deg').value)
        self.scan_timeout = float(self.get_parameter('scan_timeout').value)

        if self.clear_distance <= self.stop_distance:
            self.get_logger().warn(
                'clear_distance should be larger than stop_distance, '
                'otherwise the robot may flicker between STOP and MOVE')

        self.obstacle_detected = None  # None=unknown, True=obstacle, False=clear
        self.last_scan_time = None     # wall-clock time of the last /scan
        self.scan_lost = False         # True while the watchdog has fired

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.watchdog_timer = self.create_timer(0.2, self.watchdog_callback)

        self.get_logger().info(
            f'Detector started: stop < {self.stop_distance} m, '
            f'clear > {self.clear_distance} m, '
            f'speed {self.forward_speed} m/s, '
            f'sector +/-{self.half_angle} deg, '
            f'scan timeout {self.scan_timeout} s')

    def publish_velocity(self, speed):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(speed)
        msg.twist.angular.z = 0.0
        self.cmd_pub.publish(msg)

    def watchdog_callback(self):
        if self.last_scan_time is None:
            self.publish_velocity(0.0)
            self.get_logger().info(
                'Waiting for first /scan message...',
                throttle_duration_sec=2.0)
            return

        silence = time.monotonic() - self.last_scan_time
        if silence > self.scan_timeout:
            self.publish_velocity(0.0)
            if not self.scan_lost:
                self.scan_lost = True
                self.obstacle_detected = None  # forget old state
                self.get_logger().error(
                    f'NO /scan for {silence:.1f} s - STOPPING (watchdog)')

    def nearest_in_front(self, msg):
        half = math.radians(self.half_angle)
        nearest = None
        for i, d in enumerate(msg.ranges):
            if math.isnan(d):
                continue
            angle = msg.angle_min + i * msg.angle_increment
            angle = math.atan2(math.sin(angle), math.cos(angle))
            if abs(angle) > half:
                continue
            if d < msg.range_min:      # includes -inf: too close to measure
                d = 0.0
            elif d > msg.range_max:    # includes +inf: nothing in range
                d = msg.range_max
            if nearest is None or d < nearest:
                nearest = d
        return nearest

    def scan_callback(self, msg):
        self.last_scan_time = time.monotonic()
        if self.scan_lost:
            self.scan_lost = False
            self.get_logger().info('/scan is back - checking path again')

        nearest = self.nearest_in_front(msg)
        if nearest is None:
            self.publish_velocity(0.0)
            self.get_logger().warn(
                'No usable readings in front sector - stopping',
                throttle_duration_sec=2.0)
            return

        if nearest < self.stop_distance:
            new_state = True
        elif nearest > self.clear_distance:
            new_state = False
        elif self.obstacle_detected is None:
            new_state = True           # unsure at start: stay stopped
        else:
            new_state = self.obstacle_detected  # hysteresis: keep previous

        if new_state != self.obstacle_detected:
            self.obstacle_detected = new_state
            if new_state:
                self.get_logger().warn(
                    f'OBSTACLE DETECTED at {nearest:.2f} m - STOPPING')
            else:
                self.get_logger().info(
                    f'PATH CLEAR at {nearest:.2f} m - MOVING')
        else:
            state = 'STOPPED' if new_state else 'MOVING'
            self.get_logger().info(
                f'{state}, nearest = {nearest:.2f} m',
                throttle_duration_sec=2.0)

        self.publish_velocity(0.0 if new_state else self.forward_speed)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for _ in range(5):
            try:
                node.publish_velocity(0.0)
            except Exception:
                break
            time.sleep(0.05)
        node.get_logger().info('Shutting down - stop command sent.')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
