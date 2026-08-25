#!/usr/bin/env python3
"""Scripted obstacle-avoiding wanderer - the "expert" the network imitates.

This is plain reactive logic, no learning. Its job is to drive the car around
the arena without hitting anything so that collect_data.py can record thousands
of (lidar -> action) examples for free. Deliberate randomness keeps the dataset
from collapsing onto one trajectory.
"""
import random

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import LaserScan

from mini_car.lidar_utils import scan_to_features, sector_mins

SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=5,
)


class SafetyWander(Node):
    def __init__(self):
        super().__init__('safety_wander')

        self.declare_parameter('max_speed', 0.45)       # m/s
        self.declare_parameter('max_turn', 1.4)         # rad/s
        self.declare_parameter('stop_distance', 0.55)   # m - back off inside this
        self.declare_parameter('slow_distance', 1.30)   # m - start slowing here

        self.v_max = self.get_parameter('max_speed').value
        self.w_max = self.get_parameter('max_turn').value
        self.d_stop = self.get_parameter('stop_distance').value
        self.d_slow = self.get_parameter('slow_distance').value

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, SENSOR_QOS)

        # persistent turn direction so the car commits instead of dithering
        self.turn_sign = random.choice([-1.0, 1.0])
        self.escape_ticks = 0
        self.wander_bias = 0.0
        self.tick = 0

        self.get_logger().info('safety_wander running - this is the training expert')

    def on_scan(self, msg: LaserScan):
        feat = scan_to_features(msg.ranges)
        right, fright, front, fleft, left = sector_mins(feat)

        # denormalise the sectors we reason about in metres
        from mini_car.lidar_utils import RANGE_MAX
        d_front = front * RANGE_MAX
        d_fl, d_fr = fleft * RANGE_MAX, fright * RANGE_MAX
        d_l, d_r = left * RANGE_MAX, right * RANGE_MAX

        self.tick += 1
        # every ~4 s pick a new gentle steering bias -> varied training data
        if self.tick % 40 == 0:
            self.wander_bias = random.uniform(-0.25, 0.25)

        cmd = Twist()

        if self.escape_ticks > 0:
            # committed escape manoeuvre: reverse and pivot
            self.escape_ticks -= 1
            cmd.linear.x = -0.16
            cmd.angular.z = self.turn_sign * self.w_max

        elif d_front < self.d_stop or min(d_fl, d_fr) < self.d_stop * 0.8:
            # too close to steer out of - commit to backing away
            self.turn_sign = 1.0 if (d_l + d_fl) > (d_r + d_fr) else -1.0
            self.escape_ticks = 12
            cmd.linear.x = -0.16
            cmd.angular.z = self.turn_sign * self.w_max

        elif d_front < self.d_slow:
            # obstacle ahead but there is room: slow down and steer to open side
            openness = (d_l + d_fl) - (d_r + d_fr)
            self.turn_sign = 1.0 if openness > 0 else -1.0
            closeness = 1.0 - (d_front - self.d_stop) / (self.d_slow - self.d_stop)
            closeness = max(0.0, min(1.0, closeness))
            cmd.linear.x = self.v_max * (1.0 - 0.75 * closeness)
            cmd.angular.z = self.turn_sign * self.w_max * (0.45 + 0.55 * closeness)

        else:
            # clear ahead: cruise, nudged away from whichever wall is nearer
            cmd.linear.x = self.v_max
            drift = 0.35 * (d_l - d_r) / max(d_l + d_r, 0.1)
            cmd.angular.z = max(-0.8, min(0.8, drift + self.wander_bias))

        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = SafetyWander()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass          # Ctrl-C, or a supervisor sent SIGTERM - both are normal
    finally:
        node.pub.publish(Twist())   # leave the car stopped
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
