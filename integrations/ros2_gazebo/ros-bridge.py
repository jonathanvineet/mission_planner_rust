#!/usr/bin/env python3
"""Read ROS 2 topics and emit versioned JSON lines for Mission Planner RS."""

import argparse
import json
import math
import os

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock


def emit(kind, **fields):
    print(json.dumps({"version": 1, "kind": kind, **fields}, separators=(",", ":"), allow_nan=False), flush=True)


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def quaternion_yaw(q):
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(norm) or norm < 1e-9:
        return None
    x, y, z, w = (q.x / norm, q.y / norm, q.z / norm, q.w / norm)
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class Bridge(Node):
    def __init__(self, odometry_topic):
        super().__init__(f"missionplanner_ros_bridge_{os.getpid()}")
        self.clock = None
        self.last_clock = None
        self.odometry = None
        self.create_subscription(Clock, "/clock", self.receive_clock, qos_profile_sensor_data)
        self.create_subscription(Odometry, odometry_topic, self.receive_odometry, qos_profile_sensor_data)
        self.create_timer(0.1, self.publish_samples)
        emit("ready")

    def receive_clock(self, message):
        now = stamp_ns(message.clock)
        if self.clock is not None and now < self.clock:
            self.odometry = None
            emit("reset")
        self.clock = now

    def receive_odometry(self, message):
        self.odometry = message

    def publish_samples(self):
        if self.clock is not None and self.clock != self.last_clock:
            emit("clock", time_ns=self.clock)
            self.last_clock = self.clock
        if self.odometry is None:
            return
        message, self.odometry = self.odometry, None
        pose = message.pose.pose
        xyz = [pose.position.x, pose.position.y, pose.position.z]
        yaw = quaternion_yaw(pose.orientation)
        if yaw is not None and all(map(math.isfinite, xyz)):
            emit("odometry", frame=message.header.frame_id, child_frame=message.child_frame_id,
                 position=xyz, yaw=yaw)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--odometry", default="/odometry")
    args = parser.parse_args()
    rclpy.init()
    node = Bridge(args.odometry)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, BrokenPipeError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
