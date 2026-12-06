#!/usr/bin/env python3
"""Record the estimated and true trajectories during a replay (pipeline step 4, Implementation Proposal 4).

Writes, in TUM format ("t x y z qx qy qz qw", t = simulation time):
  traj_est.tum   the SLAM pose map -> base_footprint, looked up at every /scan time
  traj_gt.tum    the true pose, /ground_truth (world frame, every message)
  traj_odom.tum  the odometry the SLAM was given, /odom (to measure how much SLAM improves on it)
and publishes /path_est and /path_gt (nav_msgs/Path, map frame) so RViz2 shows estimated vs. true path. The true
path is re-expressed relative to its first pose, which is where the SLAM map frame starts.

  python3 Code/evaluation/pose_recorder.py --ros-args -p use_sim_time:=true -p out_dir:=<run folder>
"""
import math
import os

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

GIVE_UP_AFTER = 5.0      # s (sim time): drop a scan time that never becomes transformable (e.g. before the map exists)


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def tum(t, p, q):
    return f'{t:.6f} {p.x:.6f} {p.y:.6f} {p.z:.6f} {q.x:.6f} {q.y:.6f} {q.z:.6f} {q.w:.6f}\n'


class PoseRecorder(Node):
    def __init__(self):
        super().__init__('pose_recorder')
        self.declare_parameter('out_dir', '.')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('odom_topic', '/odom')
        out = self.get_parameter('out_dir').value
        os.makedirs(out, exist_ok=True)
        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.f_est = open(os.path.join(out, 'traj_est.tum'), 'w')
        self.f_gt = open(os.path.join(out, 'traj_gt.tum'), 'w')
        self.f_odom = open(os.path.join(out, 'traj_odom.tum'), 'w')
        self.n_est = self.n_gt = self.n_dropped = 0

        self.tf_buffer = Buffer(cache_time=Duration(seconds=60.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pending = []                       # scan times waiting for their map -> base transform
        self.gt0 = None
        self.path_est = Path()
        self.path_gt = Path()
        self.path_est.header.frame_id = self.path_gt.header.frame_id = self.map_frame
        self.pub_est = self.create_publisher(Path, '/path_est', 1)
        self.pub_gt = self.create_publisher(Path, '/path_gt', 1)

        self.create_subscription(LaserScan, '/scan', self.on_scan, 50)
        self.create_subscription(Odometry, '/ground_truth', self.on_gt, 200)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self.on_odom, 200)
        # Listen to /map for the whole run (and ignore it): RTAB-Map (Configs C, E) builds and publishes its map only
        # while something subscribes. With RViz2 open that was RViz2; without it the map saver found no map at the end.
        self.create_subscription(OccupancyGrid, '/map', lambda msg: None, 1)
        self.create_timer(0.05, self.process_pending)
        self.create_timer(0.5, self.publish_paths)

    def on_scan(self, msg):
        self.pending.append(msg.header.stamp)

    def process_pending(self):
        still = []
        newest = self.get_clock().now().nanoseconds * 1e-9
        for st in self.pending:
            t = Time.from_msg(st)
            if self.tf_buffer.can_transform(self.map_frame, self.base_frame, t):
                tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, t)
                p, q = tf.transform.translation, tf.transform.rotation
                self.f_est.write(tum(stamp_s(st), p, q))
                self.n_est += 1
                ps = PoseStamped()
                ps.header.frame_id, ps.header.stamp = self.map_frame, st
                ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = p.x, p.y, p.z
                ps.pose.orientation = q
                self.path_est.poses.append(ps)
            elif newest - stamp_s(st) > GIVE_UP_AFTER:
                self.n_dropped += 1
            else:
                still.append(st)
        self.pending = still

    def on_gt(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.f_gt.write(tum(stamp_s(msg.header.stamp), p, q))
        self.n_gt += 1
        if self.gt0 is None:
            self.gt0 = (p.x, p.y, yaw_of(q))
        if self.n_gt % 10 == 0:                 # 5 Hz is plenty for the display
            x0, y0, a0 = self.gt0
            dx, dy = p.x - x0, p.y - y0
            ps = PoseStamped()
            ps.header.frame_id, ps.header.stamp = self.map_frame, msg.header.stamp
            ps.pose.position.x = math.cos(-a0) * dx - math.sin(-a0) * dy
            ps.pose.position.y = math.sin(-a0) * dx + math.cos(-a0) * dy
            rel = yaw_of(q) - a0
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(rel / 2), math.cos(rel / 2)
            self.path_gt.poses.append(ps)

    def on_odom(self, msg):
        self.f_odom.write(tum(stamp_s(msg.header.stamp), msg.pose.pose.position, msg.pose.pose.orientation))

    def publish_paths(self):
        now = self.get_clock().now().to_msg()
        self.path_est.header.stamp = self.path_gt.header.stamp = now
        self.pub_est.publish(self.path_est)
        self.pub_gt.publish(self.path_gt)

    def close(self):
        for f in (self.f_est, self.f_gt, self.f_odom):
            f.close()
        self.get_logger().info(f'saved {self.n_est} estimated poses ({self.n_dropped} scans without a map pose), '
                               f'{self.n_gt} ground-truth poses')


def main():
    rclpy.init()
    node = PoseRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.process_pending()
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
