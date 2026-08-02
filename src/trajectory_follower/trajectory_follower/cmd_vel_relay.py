#!/usr/bin/env python3
# =============================================================================
# cmd_vel_relay.py — Relays Twist from Nav2 to TwistStamped for diff_drive_controller
# =============================================================================
#
# WHY THIS FILE EXISTS:
#   The diff_drive_controller registers both Twist and TwistStamped subscribers
#   on ~/cmd_vel. When the Nav2 controller_server (which publishes Twist)
#   is remapped directly to the same topic, ROS 2 DDS sees two different types
#   on one topic name, causing "contains more than one type" errors.
#
#   This relay node avoids the conflict:
#     Nav2 controller_server → /cmd_vel (Twist, clean topic)
#     relay node subscribes /cmd_vel (Twist) → publishes /bumperbot_controller/cmd_vel (TwistStamped)
#
#   The relay publishes as TwistStamped since the diff_drive_controller
#   with use_stamped_vel=true expects TwistStamped.
# =============================================================================

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped


class CmdVelRelay(Node):
    def __init__(self):
        super().__init__('cmd_vel_relay')

        self.declare_parameter('input_topic', '/cmd_vel')
        self.declare_parameter('output_topic', '/bumperbot_controller/cmd_vel')

        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value

        self.pub = self.create_publisher(TwistStamped, output_topic, 10)
        # Subscribe to Twist (Nav2 controller_server publishes Twist, not TwistStamped)
        self.sub = self.create_subscription(
            Twist, input_topic, self._relay, 10)

        self.get_logger().info(f'Relaying Twist from {input_topic} → TwistStamped to {output_topic}')

    def _relay(self, msg: Twist):
        # Convert Twist to TwistStamped
        stamped_msg = TwistStamped()
        stamped_msg.header.stamp = self.get_clock().now().to_msg()
        stamped_msg.header.frame_id = 'base_footprint'
        stamped_msg.twist = msg
        self.pub.publish(stamped_msg)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
