#!/usr/bin/env python3
"""Record (lidar -> action) pairs while the expert drives.

Pairing rule: cache the newest scan, and when a /cmd_vel arrives attribute it to
that scan. The expert publishes inside its scan callback, so this recovers the
true cause-and-effect pair rather than a lagged one.
"""
import os
from datetime import datetime

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import LaserScan

from mini_car.lidar_utils import scan_to_features

SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=5,
)


class Collector(Node):
    def __init__(self):
        super().__init__('collect_data')

        default_dir = os.path.expanduser('~/ros2_ws/data')
        self.declare_parameter('output_dir', default_dir)
        self.declare_parameter('target_samples', 6000)

        self.out_dir = self.get_parameter('output_dir').value
        self.target = int(self.get_parameter('target_samples').value)
        os.makedirs(self.out_dir, exist_ok=True)

        self.X, self.Y = [], []
        self.latest = None
        self.saved = False

        self.create_subscription(LaserScan, 'scan', self.on_scan, SENSOR_QOS)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_timer(5.0, self.report)

        self.get_logger().info(
            f'recording up to {self.target} samples -> {self.out_dir}')

    def on_scan(self, msg: LaserScan):
        self.latest = scan_to_features(msg.ranges)

    def on_cmd(self, msg: Twist):
        if self.latest is None or self.saved:
            return
        self.X.append(self.latest)
        self.Y.append([msg.linear.x, msg.angular.z])
        if len(self.X) >= self.target:
            self.save()
            self.get_logger().info('target reached - Ctrl-C to stop everything')

    def report(self):
        if not self.saved:
            self.get_logger().info(f'samples: {len(self.X)} / {self.target}')

    def save(self):
        if self.saved or not self.X:
            return
        self.saved = True
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        path = os.path.join(self.out_dir, f'drive_{stamp}.npz')
        X = np.asarray(self.X, dtype=np.float32)
        Y = np.asarray(self.Y, dtype=np.float32)
        np.savez_compressed(path, X=X, Y=Y)
        # stable alias so train_policy.py needs no arguments
        latest = os.path.join(self.out_dir, 'latest.npz')
        np.savez_compressed(latest, X=X, Y=Y)
        self.get_logger().info(f'saved {X.shape[0]} samples -> {path}')
        self.get_logger().info(f'also wrote {latest}')


def main():
    rclpy.init()
    node = Collector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        node.get_logger().info('interrupted - saving what we have')
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
