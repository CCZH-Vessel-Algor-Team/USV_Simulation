"""Disposable simulation command producer: no serial, MAVROS or authorization."""
import sys

import rclpy
from usv_px4_hitl.msg import HitlThrustCommand


def main():
    topic, session = sys.argv[1], int(sys.argv[2])
    rclpy.init(args=[])
    node = rclpy.create_node('isolated_hitl_command_source')
    publisher = node.create_publisher(HitlThrustCommand, topic, 1)
    sequence = 0

    def publish():
        nonlocal sequence
        sequence += 1
        message = HitlThrustCommand(session_id=session, sequence=sequence, left=0.1, right=0.1)
        message.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(message)

    timer = node.create_timer(0.02, publish)
    try:
        rclpy.spin(node)
    finally:
        # Deliberately no final zero; the Gazebo gate must enforce expiry.
        node.destroy_timer(timer)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
