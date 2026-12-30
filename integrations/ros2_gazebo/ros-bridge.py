#!/usr/bin/env python3
"""Read ROS 2 topics and emit versioned JSON lines for Mission Planner RS."""

import argparse
import base64
import json
import math
import os

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformException, TransformListener

MAX_MAP_SIDE = 4096
MAX_MAP_CELLS = 4 * 1024 * 1024
MAP_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
LIVE_MAP_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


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
    def __init__(self, odometry_topic, map_topic, base_frame):
        super().__init__(f"missionplanner_ros_bridge_{os.getpid()}")
        self.clock = None
        self.last_clock = None
        self.odometry = None
        self.map_message = None
        self.last_map = None
        self.map_frame = None
        self.base_frame = base_frame
        self.last_pose = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(OccupancyGrid, map_topic, self.receive_map, MAP_QOS)
        # Volatile publishers cannot satisfy the transient-local subscription.
        self.create_subscription(OccupancyGrid, map_topic, self.receive_map, LIVE_MAP_QOS)
        self.create_timer(0.5, self.publish_map)
        self.create_subscription(Clock, "/clock", self.receive_clock, qos_profile_sensor_data)
        self.create_subscription(Odometry, odometry_topic, self.receive_odometry, qos_profile_sensor_data)
        self.create_timer(0.1, self.publish_samples)
        self.create_subscription(String, "/sar/status", self.sar_status, 1)
        self.create_subscription(Image, "/sar/preview", self.sar_preview, 1)
        emit("ready")

    def sar_preview(self, image):
        if (image.encoding == 'rgb8' and image.width == 240 and image.height == 180
                and image.step == 720 and len(image.data) == 129600):
            emit("sar_preview", rgb=base64.b64encode(image.data).decode("ascii"))

    def sar_status(self, message):
        if not self.map_frame or len(message.data) > 131072:
            return
        try:
            report = json.loads(message.data)
            if not isinstance(report, dict) or report.get("frame") != "odom":
                return
            tf = self.tf_buffer.lookup_transform(self.map_frame, "odom", Time()).transform
            yaw = quaternion_yaw(tf.rotation)
            if yaw is None:
                return
            emit("sar", frame=self.map_frame, offset=[tf.translation.x, tf.translation.y],
                 yaw=yaw, report=report)
        except (TransformException, ValueError, RecursionError):
            return

    def receive_clock(self, message):
        now = stamp_ns(message.clock)
        if self.clock is not None and now < self.clock:
            self.odometry = None
            self.map_message = None
            self.last_pose = None
            self.tf_listener.unregister()
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            emit("reset")
        self.clock = now

    def receive_odometry(self, message):
        self.odometry = message

    def receive_map(self, message):
        info = message.info
        if (message.header.frame_id and 0 < info.width <= MAX_MAP_SIDE
                and 0 < info.height <= MAX_MAP_SIDE
                and info.width * info.height <= MAX_MAP_CELLS
                and len(message.data) == info.width * info.height):
            self.map_message = message

    def publish_map(self):
        if self.map_message is None:
            return
        message, self.map_message = self.map_message, None
        info = message.info
        origin = [info.origin.position.x, info.origin.position.y]
        yaw = quaternion_yaw(info.origin.orientation)
        if yaw is None or not all(map(math.isfinite, origin)) or not 0 < info.resolution < math.inf:
            return

        cells = message.data.tobytes()
        frame = message.header.frame_id
        # The two subscriptions can receive the same map from a latched publisher.
        key = (frame, info.width, info.height, info.resolution, tuple(origin), yaw,
               stamp_ns(message.header.stamp), cells)
        if key == self.last_map:
            return
        self.last_map = key
        self.map_frame = frame
        emit("map", frame=frame, width=info.width, height=info.height,
             resolution_m=info.resolution, origin=origin, yaw=yaw,
             cells=base64.b64encode(cells).decode("ascii"))

    def publish_pose(self):
        if self.map_frame is None:
            return
        try:
            transform = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            if self.last_pose is not None:
                self.last_pose = None
                emit("pose_missing")
            return
        position = [transform.transform.translation.x, transform.transform.translation.y]
        yaw = quaternion_yaw(transform.transform.rotation)
        stamp = stamp_ns(transform.header.stamp)
        # After a simulation reset, never show a transform from the future.
        if stamp and self.clock is not None and stamp > self.clock + 500_000_000:
            return
        key = (self.map_frame, stamp, tuple(position), yaw)
        if key != self.last_pose and yaw is not None and all(map(math.isfinite, position)):
            self.last_pose = key
            emit("map_pose", frame=self.map_frame, position=position, yaw=yaw)

    def publish_samples(self):
        if self.clock is not None and self.clock != self.last_clock:
            emit("clock", time_ns=self.clock)
            self.last_clock = self.clock
        self.publish_pose()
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
    parser.add_argument("--map", dest="map_topic", default="/map")
    parser.add_argument("--base-frame", default="base_link")
    args = parser.parse_args()
    rclpy.init()
    node = Bridge(args.odometry, args.map_topic, args.base_frame)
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
