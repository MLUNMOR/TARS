#!/usr/bin/env python3
"""Publish full URDF to a topic."""

import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import String


def main():
    if len(sys.argv) < 2:
        print("Usage: publish_urdf.py <urdf_file> [topic]")
        sys.exit(1)

    urdf_file = sys.argv[1]
    topic = sys.argv[2] if len(sys.argv) > 2 else '/robot_description_full'

    with open(urdf_file, 'r') as f:
        urdf_content = f.read()

    rclpy.init()
    node = Node('urdf_publisher')

    # Use transient local durability for late-joining subscribers
    qos = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST
    )
    pub = node.create_publisher(String, topic, qos)

    msg = String()
    msg.data = urdf_content

    # Wait for subscriber
    print(f'Waiting for subscriber on {topic}...')
    while pub.get_subscription_count() == 0:
        rclpy.spin_once(node, timeout_sec=0.1)

    print('Publishing URDF...')
    pub.publish(msg)
    print('Published!')

    # Give time for message to be delivered
    rclpy.spin_once(node, timeout_sec=0.5)

    rclpy.shutdown()


if __name__ == '__main__':
    main()