#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class JointStateToOdom(Node):
    def __init__(self):
        super().__init__('joint_state_to_odom')

        # Parameters matching your ESP32 sketch
        self.declare_parameter('wheel_radius', 0.022)
        self.declare_parameter('wheel_separation', 0.15)
        self.declare_parameter('right_wheel_joint', 'wheel_right_joint')
        self.declare_parameter('left_wheel_joint', 'wheel_left_joint')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_tf', True)

        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.wheel_separation = self.get_parameter('wheel_separation').value
        self.right_joint_name = self.get_parameter('right_wheel_joint').value
        self.left_joint_name = self.get_parameter('left_wheel_joint').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.publish_tf = self.get_parameter('publish_tf').value

        # Odometry state
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.prev_right_pos = None
        self.prev_left_pos = None
        self.prev_time = None

        # BEST_EFFORT QoS to match ESP32 /joint_states publisher
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.joint_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            sensor_qos,
        )

        # RELIABLE QoS for /odom (standard for Nav2, RViz, and EKF)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.get_logger().info(
            f'Started joint_state_to_odom (R={self.wheel_radius} m, L={self.wheel_separation} m, '
            f'TF: {self.odom_frame} -> {self.base_frame})'
        )

    def joint_state_callback(self, msg: JointState):
        try:
            r_idx = msg.name.index(self.right_joint_name)
            l_idx = msg.name.index(self.left_joint_name)
        except ValueError:
            self.get_logger().warn(
                f'Expected joints [{self.right_joint_name}, {self.left_joint_name}], got {msg.name}',
                throttle_duration_sec=2.0,
            )
            return

        if len(msg.position) <= max(r_idx, l_idx):
            return

        right_pos = msg.position[r_idx]
        left_pos = msg.position[l_idx]

        # Use ESP32 synced epoch timestamp if valid; otherwise use host clock
        if msg.header.stamp.sec > 1_000_000_000:
            stamp = msg.header.stamp
            now_sec = stamp.sec + stamp.nanosec * 1e-9
        else:
            now = self.get_clock().now()
            stamp = now.to_msg()
            now_sec = now.nanoseconds * 1e-9

        # First message only initializes previous wheel positions
        if self.prev_right_pos is None:
            self.prev_right_pos = right_pos
            self.prev_left_pos = left_pos
            self.prev_time = now_sec
            return

        dt = now_sec - self.prev_time
        d_right_rad = right_pos - self.prev_right_pos
        d_left_rad = left_pos - self.prev_left_pos

        self.prev_right_pos = right_pos
        self.prev_left_pos = left_pos
        self.prev_time = now_sec

        # Linear travel of each wheel (meters)
        d_right = d_right_rad * self.wheel_radius
        d_left = d_left_rad * self.wheel_radius

        # Midpoint (RK2) differential drive integration
        d_center = 0.5 * (d_right + d_left)
        d_theta = (d_right - d_left) / self.wheel_separation

        self.x += d_center * math.cos(self.theta + 0.5 * d_theta)
        self.y += d_center * math.sin(self.theta + 0.5 * d_theta)
        self.theta = math.atan2(
            math.sin(self.theta + d_theta),
            math.cos(self.theta + d_theta),
        )

        # Twist from wheel velocities if available, else fallback to finite difference
        if len(msg.velocity) > max(r_idx, l_idx):
            v_right = msg.velocity[r_idx] * self.wheel_radius
            v_left = msg.velocity[l_idx] * self.wheel_radius
            vx = 0.5 * (v_right + v_left)
            wz = (v_right - v_left) / self.wheel_separation
        elif dt > 1e-6:
            vx = d_center / dt
            wz = d_theta / dt
        else:
            vx = 0.0
            wz = 0.0

        # Yaw -> quaternion
        qz = math.sin(0.5 * self.theta)
        qw = math.cos(0.5 * self.theta)

        # Publish /odom
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.pose.covariance = [
            1e-3, 0.0,  0.0,  0.0, 0.0, 0.0,
            0.0,  1e-3, 0.0,  0.0, 0.0, 0.0,
            0.0,  0.0,  1e6,  0.0, 0.0, 0.0,
            0.0,  0.0,  0.0,  1e6, 0.0, 0.0,
            0.0,  0.0,  0.0,  0.0, 1e6, 0.0,
            0.0,  0.0,  0.0,  0.0, 0.0, 1e-2,
        ]

        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.linear.z = 0.0
        odom.twist.twist.angular.x = 0.0
        odom.twist.twist.angular.y = 0.0
        odom.twist.twist.angular.z = wz

        odom.twist.covariance = [
            1e-3, 0.0,  0.0,  0.0, 0.0, 0.0,
            0.0,  1e-3, 0.0,  0.0, 0.0, 0.0,
            0.0,  0.0,  1e6,  0.0, 0.0, 0.0,
            0.0,  0.0,  0.0,  1e6, 0.0, 0.0,
            0.0,  0.0,  0.0,  0.0, 1e6, 0.0,
            0.0,  0.0,  0.0,  0.0, 0.0, 1e-2,
        ]

        self.odom_pub.publish(odom)

        # Broadcast odom -> base_link TF
        if self.publish_tf:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.translation.z = 0.0
            t.transform.rotation.x = 0.0
            t.transform.rotation.y = 0.0
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = JointStateToOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()