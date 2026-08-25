#!/usr/bin/env python3
"""Drive the car with the trained network, behind a two-sensor safety layer.

The learned policy proposes; a deterministic reflex disposes. A neural network
is never the last line of defence.

The reflex watches BOTH sensors, and it has to:
  * the 2D lidar sees wide (270 deg) but only in a plane 60 mm up, so it is
    blind to low obstacles;
  * the depth camera sees genuinely 3D but only across a 66 deg cone.
Either one alone leaves a hole. Taking the minimum of the two closes it.

The policy network itself still reads lidar only - that is what it was trained
on, and feeding it depth without retraining would be a silent mismatch. The
depth channel enters through the reflex, where it needs no training to be
correct.
"""
import os

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
import torch
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String

from mini_car.lidar_utils import RANGE_MAX, scan_to_features, sector_mins
from mini_car.model import DrivePolicy

SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=5,
)


class PolicyDriver(Node):
    def __init__(self):
        super().__init__('drive_policy')

        self.declare_parameter('model_path', os.path.expanduser('~/ros2_ws/data/policy.pt'))
        self.declare_parameter('emergency_distance', 0.30)
        self.declare_parameter('enable_safety', True)
        self.declare_parameter('use_depth', True)
        self.declare_parameter('depth_timeout', 1.0)   # s before depth is stale

        path = self.get_parameter('model_path').value
        self.d_emerg = float(self.get_parameter('emergency_distance').value)
        self.safety_on = bool(self.get_parameter('enable_safety').value)
        self.use_depth = bool(self.get_parameter('use_depth').value)
        self.depth_timeout = float(self.get_parameter('depth_timeout').value)

        if not os.path.exists(path):
            raise SystemExit('no model at ' + path +
                             ' - train one first (python3 -m mini_car.train_policy)')

        ck = torch.load(path, map_location='cpu', weights_only=True)
        self.model = DrivePolicy(bins=ck['bins'],
                                 v_scale=ck['v_scale'], w_scale=ck['w_scale'])
        self.model.load_state_dict(ck['state_dict'])
        self.model.eval()
        torch.set_num_threads(1)

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pub_override = self.create_publisher(Bool, 'safety_override', 10)
        self.pub_source = self.create_publisher(String, 'safety_source', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, SENSOR_QOS)
        self.create_subscription(Float32, 'depth/obstacle_distance', self.on_depth, 10)

        self.depth_dist = float('inf')
        self.depth_stamp = None
        self.escape_ticks = 0
        self.turn_sign = 1.0
        self.n_lidar = 0
        self.n_depth = 0

        self.get_logger().info('policy loaded from %s (val_loss=%.5f)'
                               % (path, ck.get('val_loss', float('nan'))))
        self.get_logger().info('safety reflex %s at %.2f m | depth channel %s'
                               % ('ON' if self.safety_on else 'OFF', self.d_emerg,
                                  'ON' if self.use_depth else 'OFF'))

    def on_depth(self, msg: Float32):
        self.depth_dist = float(msg.data)
        self.depth_stamp = self.get_clock().now()

    def depth_is_fresh(self):
        if not self.use_depth or self.depth_stamp is None:
            return False
        age = (self.get_clock().now() - self.depth_stamp).nanoseconds * 1e-9
        return age < self.depth_timeout

    def on_scan(self, msg: LaserScan):
        feat = scan_to_features(msg.ranges)

        with torch.no_grad():
            v, w = self.model(torch.from_numpy(feat).unsqueeze(0))[0].tolist()

        override = False
        source = 'none'

        if self.safety_on:
            right, fright, front, fleft, left = sector_mins(feat)
            d_lidar = min(front, fleft, fright) * RANGE_MAX
            d_depth = self.depth_dist if self.depth_is_fresh() else float('inf')
            d_front = min(d_lidar, d_depth)
            source = 'depth' if d_depth < d_lidar else 'lidar'

            if self.escape_ticks > 0:
                self.escape_ticks -= 1
                v, w = -0.12, self.turn_sign * 1.2
                override = True
            elif d_front < self.d_emerg:
                # commit to an escape so we do not oscillate on the threshold.
                # steer using lidar sectors - the depth cone is too narrow to
                # tell us which way is more open.
                self.turn_sign = 1.0 if left > right else -1.0
                self.escape_ticks = 10
                v, w = -0.12, self.turn_sign * 1.2
                override = True
                if source == 'depth':
                    self.n_depth += 1
                    self.get_logger().warn(
                        'DEPTH override #%d: low obstacle at %.2f m (lidar saw %.2f m - blind to it)'
                        % (self.n_depth, d_depth, d_lidar))
                else:
                    self.n_lidar += 1
                    self.get_logger().warn('lidar override #%d: obstacle at %.2f m'
                                           % (self.n_lidar, d_lidar))
            elif v > 0.0 and d_front < self.d_emerg * 2.0:
                v = min(v, 0.12)

        cmd = Twist()
        cmd.linear.x = float(np.clip(v, -0.4, 0.5))
        cmd.angular.z = float(np.clip(w, -2.5, 2.5))
        self.pub.publish(cmd)
        self.pub_override.publish(Bool(data=override))
        self.pub_source.publish(String(data=source))


def main():
    rclpy.init()
    node = PolicyDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass          # Ctrl-C, or a supervisor sent SIGTERM - both are normal
    finally:
        if rclpy.ok():
            node.get_logger().info('overrides - lidar: %d, depth: %d'
                                   % (node.n_lidar, node.n_depth))
            node.pub.publish(Twist())   # context may already be gone on SIGTERM
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
