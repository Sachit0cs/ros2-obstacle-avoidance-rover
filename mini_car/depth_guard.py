#!/usr/bin/env python3
"""Turn the RGB-D point cloud into a forward hazard reading.

Why this node exists: the 2D lidar scan plane sits 70 mm above the floor, so it
is structurally blind to anything shorter than that. The depth camera is not.
This node finds points that are (a) in front of the robot, (b) inside a corridor
as wide as the chassis, and (c) standing proud of the floor - exactly the
obstacles the lidar cannot report.

FRAME NOTE, established by measuring the known floor rather than assuming:
/rgbd/points arrives in the camera_link frame using ROS axes (x forward, y left,
z up) - NOT the optical convention - and the camera's downward pitch is NOT
baked in, so this node undoes it. The check that matters is that the floor reads
0.00 m at every distance. If it instead climbs with range, something upstream is
tilted: that symptom is what exposed a 10 mm caster error in the URDF that had
the whole chassis resting nose-up.

Publishes:
  /depth/obstacle_distance  std_msgs/Float32         metres to nearest hazard (inf = clear)
  /depth/obstacle_detected  std_msgs/Bool            hazard inside trigger_distance
  /depth/hazard_points      sensor_msgs/PointCloud2  the offending points, for RViz
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Float32

SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=2,
)


class DepthGuard(Node):
    def __init__(self):
        super().__init__('depth_guard')

        # these three must match description/mini_car.urdf.xacro
        self.declare_parameter('cam_height', 0.100)     # lens height above floor
        self.declare_parameter('cam_offset_x', 0.072)   # forward of base_link
        self.declare_parameter('cam_pitch', 0.21)       # rad, nose-down

        self.declare_parameter('corridor_half_width', 0.11)
        self.declare_parameter('min_height', 0.025)     # floor noise sits below this
        self.declare_parameter('max_height', 0.350)     # above this = overhead
        self.declare_parameter('near_x', 0.10)
        self.declare_parameter('far_x', 2.50)
        self.declare_parameter('trigger_distance', 0.45)
        self.declare_parameter('min_points', 20)        # reject speckle
        self.declare_parameter('debug', False)

        g = self.get_parameter
        self.cam_h = float(g('cam_height').value)
        self.off_x = float(g('cam_offset_x').value)
        self.pitch = float(g('cam_pitch').value)
        self.half_w = float(g('corridor_half_width').value)
        self.min_h = float(g('min_height').value)
        self.max_h = float(g('max_height').value)
        self.near_x = float(g('near_x').value)
        self.far_x = float(g('far_x').value)
        self.trigger = float(g('trigger_distance').value)
        self.min_pts = int(g('min_points').value)
        self.debug = bool(g('debug').value)

        self.cos_p = math.cos(self.pitch)
        self.sin_p = math.sin(self.pitch)

        self.pub_d = self.create_publisher(Float32, 'depth/obstacle_distance', 10)
        self.pub_b = self.create_publisher(Bool, 'depth/obstacle_detected', 10)
        self.pub_p = self.create_publisher(PointCloud2, 'depth/hazard_points', 2)
        self.create_subscription(PointCloud2, '/rgbd/points', self.on_cloud, SENSOR_QOS)

        self.frames = 0
        self.get_logger().info(
            'depth_guard up: corridor +/-%.2f m, hazard %.3f..%.2f m, trigger %.2f m'
            % (self.half_w, self.min_h, self.max_h, self.trigger))

    def on_cloud(self, msg: PointCloud2):
        try:
            pts = point_cloud2.read_points_numpy(
                msg, field_names=('x', 'y', 'z'), skip_nans=True)
        except Exception as e:
            self.get_logger().warn('cloud decode failed: %s' % e, once=True)
            self.emit(float('inf'), msg.header)
            return

        pts = np.asarray(pts, dtype=np.float32).reshape(-1, 3)
        pts = pts[np.isfinite(pts).all(axis=1)]
        if len(pts) == 0:
            self.emit(float('inf'), msg.header)
            return

        px, py, pz = pts[:, 0], pts[:, 1], pts[:, 2]
        # undo the camera's downward pitch -> gravity-aligned, then translate
        X = self.cos_p * px + self.sin_p * pz + self.off_x
        Y = py
        H = -self.sin_p * px + self.cos_p * pz + self.cam_h

        hazard = (
            (X > self.near_x) & (X < self.far_x) &
            (np.abs(Y) < self.half_w) &
            (H > self.min_h) & (H < self.max_h)
        )
        n_haz = int(hazard.sum())

        self.frames += 1
        if self.debug and self.frames % 20 == 0:
            near = (X > 0.4) & (X < 0.8) & (np.abs(Y) < 0.25)
            far = (X > 1.4) & (X < 2.2) & (np.abs(Y) < 0.25)
            fn = float(np.median(H[near])) if near.sum() > 30 else float('nan')
            ff = float(np.median(H[far])) if far.sum() > 30 else float('nan')
            # both should read ~0.00; a gap between them means a residual tilt
            self.get_logger().info(
                'floor @0.6m %+.4f  @1.8m %+.4f  (both want ~0) | hazard pts %d'
                % (fn, ff, n_haz))

        if n_haz < self.min_pts:
            self.emit(float('inf'), msg.header)
            return

        self.emit(float(X[hazard].min()), msg.header,
                  np.stack([X[hazard], Y[hazard], H[hazard]], axis=1))

    def emit(self, dist, header, cloud=None):
        self.pub_d.publish(Float32(data=dist))
        self.pub_b.publish(Bool(data=bool(dist < self.trigger)))
        if cloud is not None and len(cloud):
            header.frame_id = 'base_footprint'
            self.pub_p.publish(point_cloud2.create_cloud_xyz32(
                header, cloud.astype(np.float32).tolist()))


def main():
    rclpy.init()
    node = DepthGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass          # Ctrl-C, or a supervisor sent SIGTERM - both are normal
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
