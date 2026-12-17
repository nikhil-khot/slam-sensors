#!/usr/bin/env python3
"""Move the 3 obstacles of lab_random along their random paths (Stage 6.2).

The paths were drawn and checked beforehand by tools/level3_worlds.py (config/random_movers.yaml: timed points). Time zero is
the robot's first /ground_truth message, the same as for the route follower, so obstacles and robot stay in step. Each
obstacle gets its planned velocity plus a correction towards its planned position (true position from /mover/<name>), on every
/ground_truth message (50 Hz). Started by launch/record.launch.py for world:=lab_random; stops with it.

Parameters: paths_file (default: <tb3_slam_sim share>/config/random_movers.yaml)
"""
import math
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

K_POS = 1.5          # 1/s: correction speed per m of position error
MAX_SPEED = 0.6      # m/s


class RandomMovers(Node):
    def __init__(self):
        super().__init__('random_movers')
        default = os.path.join(get_package_share_directory('tb3_slam_sim'), 'config', 'random_movers.yaml')
        self.declare_parameter('paths_file', default)
        with open(self.get_parameter('paths_file').value) as f:
            self.paths = yaml.safe_load(f)
        self.pos, self.seg = {}, {name: 0 for name in self.paths}
        self.pubs = {name: self.create_publisher(Twist, f'/model/{name}/cmd_vel', 10) for name in self.paths}
        self.t0 = None
        self.max_error = 0.0         # m, largest distance from the planned position
        self.min_gap = math.inf      # m, smallest centre distance to the robot
        for name in self.paths:
            self.create_subscription(Odometry, f'/mover/{name}', lambda m, n=name: self.on_mover(n, m), 10)
        self.create_subscription(Odometry, '/ground_truth', self.on_robot, 50)
        self.get_logger().info(f'{len(self.paths)} obstacles: {", ".join(self.paths)}')

    def on_mover(self, name, msg):
        p = msg.pose.pose.position
        self.pos[name] = (p.x, p.y)

    def on_robot(self, msg):
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.t0 is None:
            self.t0 = now
        t, robot = now - self.t0, msg.pose.pose.position
        for name, path in self.paths.items():
            if name not in self.pos:
                continue
            k = self.seg[name]
            while k < len(path) - 2 and path[k + 1][0] <= t:
                k += 1
            self.seg[name] = k
            (ta, xa, ya), (tb, xb, yb) = path[k], path[k + 1]
            f = min(1.0, (t - ta) / (tb - ta))
            vx, vy = ((xb - xa) / (tb - ta), (yb - ya) / (tb - ta)) if t < tb else (0.0, 0.0)
            x, y = self.pos[name]
            ex, ey = xa + (xb - xa) * f - x, ya + (yb - ya) * f - y
            vx, vy = vx + K_POS * ex, vy + K_POS * ey
            s = max(1.0, math.hypot(vx, vy) / MAX_SPEED)
            cmd = Twist()
            cmd.linear.x, cmd.linear.y = vx / s, vy / s      # the obstacles never turn: their axes = the world's axes
            self.pubs[name].publish(cmd)
            self.max_error = max(self.max_error, math.hypot(ex, ey))
            self.min_gap = min(self.min_gap, math.hypot(x - robot.x, y - robot.y))


def main():
    rclpy.init()
    node = RandomMovers()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        print(f'random obstacles: at most {node.max_error * 100:.1f} cm from the planned position; '
              f'never closer to the robot than {node.min_gap:.2f} m (centre to centre)', flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
