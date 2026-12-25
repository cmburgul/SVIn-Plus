#!/usr/bin/env python3
"""Accumulate an Odometry topic into a full nav_msgs/Path for RViz.

SVIn+'s own /okvis_path is reset every `maxPathLength` (20) poses, so it only
ever shows a short tail. This keeps the whole trajectory.
usage: path_accumulator.py [odom_topic] [path_topic]
"""
import math
import sys

import rclpy
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node

MIN_STEP = 0.02  # m between stored poses


class Accumulator(Node):
    def __init__(self, odom_topic, path_topic):
        super().__init__("svin_path_accumulator")
        self.path = Path()
        self.last = None
        self.pub = self.create_publisher(Path, path_topic, 1)
        self.create_subscription(Odometry, odom_topic, self.cb, 100)
        self.create_timer(0.5, self.publish)

    def cb(self, m):
        p = m.pose.pose.position
        if self.last and math.dist(self.last, (p.x, p.y, p.z)) < MIN_STEP:
            return
        self.last = (p.x, p.y, p.z)
        ps = PoseStamped()
        ps.header = m.header
        ps.pose = m.pose.pose
        self.path.header = m.header
        self.path.poses.append(ps)

    def publish(self):
        if self.path.poses:
            self.pub.publish(self.path)


def main():
    rclpy.init()
    args = remove_ros_args(sys.argv)[1:]
    node = Accumulator(args[0] if args else "/okvis_odometry",
                       args[1] if len(args) > 1 else "/svin/full_path")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
