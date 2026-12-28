"""Publish one latched grid, then update it on request while broadcasting TF."""
import math
import sys
import threading

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import TransformBroadcaster

rclpy.init()
node = Node("missionplanner_live_map_test")
topic = sys.argv[1]
frame = sys.argv[2]
base = sys.argv[3]
pub = node.create_publisher(OccupancyGrid, topic, QoSProfile(
    depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
live_pub = node.create_publisher(OccupancyGrid, topic, 1)
tf = TransformBroadcaster(node)
pending_update = threading.Event()


def publish_map(publisher, bottom_left):
    message = OccupancyGrid()
    message.header.frame_id = frame
    message.header.stamp = node.get_clock().now().to_msg()
    message.info.width = 3
    message.info.height = 2
    message.info.resolution = 1.0
    message.info.origin.position.x = 10.0
    message.info.origin.position.y = -4.0
    message.info.origin.orientation.z = math.sin(math.pi / 4)
    message.info.origin.orientation.w = math.cos(math.pi / 4)
    message.data = [bottom_left, 0, 50, -1, 100, 0]
    publisher.publish(message)


def read_update():
    if sys.stdin.readline():
        pending_update.set()


def update():
    if pending_update.is_set():
        pending_update.clear()
        publish_map(live_pub, 100)
    transform = TransformStamped()
    transform.header.frame_id = frame
    transform.header.stamp = node.get_clock().now().to_msg()
    transform.child_frame_id = base
    transform.transform.translation.x = 9.25
    transform.transform.translation.y = -2.75
    transform.transform.rotation.w = 1.0
    tf.sendTransform(transform)


threading.Thread(target=read_update, daemon=True).start()
publish_map(pub, 0)
print("ready", flush=True)
node.create_timer(0.05, update)
rclpy.spin(node)
