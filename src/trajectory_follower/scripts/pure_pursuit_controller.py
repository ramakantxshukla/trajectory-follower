#!/usr/bin/env python3
# =============================================================================
# pure_pursuit_controller.py — Pure Pursuit Path Following Controller
# =============================================================================
#
# WHY THIS FILE EXISTS:
#   Implements the pure pursuit algorithm for trajectory following.
#   This is a standalone controller that doesn't depend on Nav2.
#
# WHAT IT DOES:
#   - Subscribes to /trajectory (nav_msgs/Path)
#   - Subscribes to /odom (nav_msgs/Odometry) for robot pose
#   - Finds the closest point on the path to the robot
#   - Projects a "lookahead" point ahead on the path
#   - Computes the arc to steer the robot toward the lookahead point
#   - Publishes cmd_vel (geometry_msgs/Twist)
#
# PURE PURSUIT ALGORITHM:
#   1. Find closest point on path to robot position
#   2. Find lookahead point: first point on path that is at least
#      lookahead_distance ahead of the robot
#   3. Compute curvature: κ = 2 * sin(α) / L
#      where α = angle from robot heading to lookahead point
#            L = distance to lookahead point
#   4. Compute angular velocity: ω = v * κ
#   5. Apply speed regulation based on curvature (slow down on sharp turns)
#
# TF REQUIREMENTS:
#   - Odometry on /odom (provides robot pose in odom frame)
#   - Path must be in the same frame as odometry (typically "odom")
#
# =============================================================================

import math
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import Twist, PoseStamped
from std_msgs.msg import Float64


def quaternion_to_yaw(q) -> float:
    """Convert a quaternion to yaw angle (radians)."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def distance_2d(x1: float, y1: float, x2: float, y2: float) -> float:
    """Euclidean distance between two 2D points."""
    return math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)


def normalize_angle(angle: float) -> float:
    """Normalize angle to [-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class PurePursuitController(Node):
    """Pure Pursuit path following controller.
    
    This controller implements the classic pure pursuit algorithm for 
    differential drive robots. It computes steering commands to follow
    a path by continuously tracking a lookahead point ahead on the path.
    """

    def __init__(self):
        super().__init__('pure_pursuit_controller')

        # ── Parameters ──────────────────────────────────────────────────
        self.declare_parameter('lookahead_distance', 0.05)
        self.declare_parameter('min_lookahead_distance', 0.05)
        self.declare_parameter('max_lookahead_distance', 0.10)
        self.declare_parameter('desired_linear_velocity', 0.2)
        self.declare_parameter('min_linear_velocity', 0.0)
        self.declare_parameter('max_linear_velocity', 0.4)
        self.declare_parameter('max_angular_velocity', 2.5)
        self.declare_parameter('goal_tolerance', 0.5)
        self.declare_parameter('use_velocity_scaled_lookahead', False)
        self.declare_parameter('lookahead_time', 1.0)
        self.declare_parameter('regulate_speed_on_curves', True)
        self.declare_parameter('curvature_slow_down_factor', 1.2)
        self.declare_parameter('controller_frequency', 20.0)
        self.declare_parameter('path_topic', '/trajectory')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')

        # Read parameters
        self.lookahead_distance = self.get_parameter('lookahead_distance').value
        self.min_lookahead_distance = self.get_parameter('min_lookahead_distance').value
        self.max_lookahead_distance = self.get_parameter('max_lookahead_distance').value
        self.desired_linear_vel = self.get_parameter('desired_linear_velocity').value
        self.min_linear_vel = self.get_parameter('min_linear_velocity').value
        self.max_linear_vel = self.get_parameter('max_linear_velocity').value
        self.max_angular_vel = self.get_parameter('max_angular_velocity').value
        self.goal_tolerance = self.get_parameter('goal_tolerance').value
        self.use_velocity_scaled_lookahead = self.get_parameter('use_velocity_scaled_lookahead').value
        self.lookahead_time = self.get_parameter('lookahead_time').value
        self.regulate_speed = self.get_parameter('regulate_speed_on_curves').value
        self.curvature_slow_factor = self.get_parameter('curvature_slow_down_factor').value
        self.controller_freq = self.get_parameter('controller_frequency').value
        self.path_topic = self.get_parameter('path_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').value

        # ── State ───────────────────────────────────────────────────────
        self.current_path: Optional[Path] = None
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.robot_velocity = 0.0
        self.odom_received = False
        self.goal_reached = False

        # ── Subscribers ─────────────────────────────────────────────────
        self.path_sub = self.create_subscription(
            Path, self.path_topic, self.path_callback, 10)
        
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self.odom_callback, 10)

        # ── Publishers ──────────────────────────────────────────────────
        self.cmd_vel_pub = self.create_publisher(
            Twist, self.cmd_vel_topic, 10)
        
        self.lookahead_pub = self.create_publisher(
            PoseStamped, '/lookahead_point', 10)
        
        self.cross_track_error_pub = self.create_publisher(
            Float64, '/cross_track_error', 10)

        # ── Control loop timer ──────────────────────────────────────────
        control_period = 1.0 / self.controller_freq
        self.control_timer = self.create_timer(control_period, self.control_loop)

        self.get_logger().info(
            f'Pure Pursuit Controller initialized:\n'
            f'  Lookahead distance: {self.lookahead_distance:.2f} m\n'
            f'  Desired velocity: {self.desired_linear_vel:.2f} m/s\n'
            f'  Goal tolerance: {self.goal_tolerance:.2f} m\n'
            f'  Controller frequency: {self.controller_freq:.1f} Hz')

    def path_callback(self, msg: Path):
        """Store the received path."""
        if len(msg.poses) < 2:
            self.get_logger().warn('Received path with < 2 poses, ignoring')
            return

        self.current_path = msg
        self.goal_reached = False
        self.get_logger().info(
            f'Received new path with {len(msg.poses)} poses, '
            f'frame: {msg.header.frame_id}')

    def odom_callback(self, msg: Odometry):
        """Update robot pose from odometry."""
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        self.robot_yaw = quaternion_to_yaw(msg.pose.pose.orientation)
        
        # Calculate velocity magnitude
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        self.robot_velocity = math.sqrt(vx * vx + vy * vy)
        
        if not self.odom_received:
            self.odom_received = True
            self.get_logger().info(
                f'Odometry received. Robot at ({self.robot_x:.2f}, {self.robot_y:.2f}), '
                f'yaw={math.degrees(self.robot_yaw):.1f}°')

    def control_loop(self):
        """Main control loop - runs at controller_frequency."""
        # Check preconditions
        if not self.odom_received:
            return

        if self.current_path is None:
            # No path yet, publish zero velocity
            self.publish_zero_velocity()
            return

        if self.goal_reached:
            self.publish_zero_velocity()
            return

        # Check if goal is reached
        goal_pose = self.current_path.poses[-1]
        distance_to_goal = distance_2d(
            self.robot_x, self.robot_y,
            goal_pose.pose.position.x, goal_pose.pose.position.y)

        if distance_to_goal < self.goal_tolerance:
            self.get_logger().info('🎯 Goal reached!')
            self.goal_reached = True
            self.publish_zero_velocity()
            return

        # Find closest point on path
        closest_idx = self.find_closest_point()
        if closest_idx is None:
            self.get_logger().warn('Could not find closest point on path')
            self.publish_zero_velocity()
            return

        # Compute cross-track error (for monitoring)
        closest_pose = self.current_path.poses[closest_idx]
        cross_track_error = distance_2d(
            self.robot_x, self.robot_y,
            closest_pose.pose.position.x, closest_pose.pose.position.y)
        
        error_msg = Float64()
        error_msg.data = cross_track_error
        self.cross_track_error_pub.publish(error_msg)

        # Find lookahead point
        lookahead_pose, lookahead_distance = self.find_lookahead_point(closest_idx)
        if lookahead_pose is None:
            self.get_logger().warn('Could not find lookahead point')
            self.publish_zero_velocity()
            return

        # Publish lookahead point for visualization
        self.lookahead_pub.publish(lookahead_pose)

        # Compute control commands
        linear_vel, angular_vel = self.compute_velocity_commands(
            lookahead_pose, lookahead_distance)

        # Publish cmd_vel
        cmd = Twist()
        cmd.linear.x = linear_vel
        cmd.angular.z = angular_vel
        self.cmd_vel_pub.publish(cmd)

        self.get_logger().debug(
            f'Control: v={linear_vel:.3f} m/s, ω={angular_vel:.3f} rad/s, '
            f'cross_track_error={cross_track_error:.3f} m')

    def find_closest_point(self) -> Optional[int]:
        """Find the index of the closest point on the path to the robot.
        
        Returns:
            Index of the closest pose in the path, or None if path is empty.
        """
        if self.current_path is None or len(self.current_path.poses) == 0:
            return None

        min_dist = float('inf')
        min_idx = 0

        for i, pose_stamped in enumerate(self.current_path.poses):
            pose = pose_stamped.pose
            dist = distance_2d(
                self.robot_x, self.robot_y,
                pose.position.x, pose.position.y)
            
            if dist < min_dist:
                min_dist = dist
                min_idx = i

        return min_idx

    def find_lookahead_point(self, start_idx: int) -> Tuple[Optional[PoseStamped], float]:
        """Find the lookahead point on the path.
        
        The lookahead point is the first point on the path (starting from
        start_idx) that is at least lookahead_distance away from the robot.
        
        Args:
            start_idx: Index to start searching from (typically closest point)
            
        Returns:
            Tuple of (lookahead_pose, actual_distance), or (None, 0.0) if not found.
        """
        # Compute adaptive lookahead distance
        if self.use_velocity_scaled_lookahead:
            # Scale lookahead based on velocity: L = v * T
            lookahead_dist = self.robot_velocity * self.lookahead_time
            lookahead_dist = max(self.min_lookahead_distance,
                                min(lookahead_dist, self.max_lookahead_distance))
        else:
            lookahead_dist = self.lookahead_distance

        # Search forward from start_idx for a point at lookahead distance
        for i in range(start_idx, len(self.current_path.poses)):
            pose = self.current_path.poses[i].pose
            dist = distance_2d(
                self.robot_x, self.robot_y,
                pose.position.x, pose.position.y)

            if dist >= lookahead_dist:
                return self.current_path.poses[i], dist

        # If no point found at lookahead distance, use the last point
        last_pose = self.current_path.poses[-1]
        dist = distance_2d(
            self.robot_x, self.robot_y,
            last_pose.pose.position.x, last_pose.pose.position.y)
        
        return last_pose, dist

    def compute_velocity_commands(self, lookahead_pose: PoseStamped, 
                                   lookahead_distance: float) -> Tuple[float, float]:
        """Compute linear and angular velocity commands using pure pursuit.
        
        Pure pursuit computes the arc curvature needed to reach the lookahead
        point, then uses that to compute angular velocity.
        
        Args:
            lookahead_pose: The target lookahead point on the path
            lookahead_distance: Distance to the lookahead point
            
        Returns:
            Tuple of (linear_velocity, angular_velocity)
        """
        # Transform lookahead point to robot frame
        dx = lookahead_pose.pose.position.x - self.robot_x
        dy = lookahead_pose.pose.position.y - self.robot_y

        # Rotate to robot frame
        cos_theta = math.cos(self.robot_yaw)
        sin_theta = math.sin(self.robot_yaw)
        
        # Point in robot frame (x forward, y left)
        lookahead_x = dx * cos_theta + dy * sin_theta
        lookahead_y = -dx * sin_theta + dy * cos_theta

        # Pure pursuit curvature: κ = 2*y / L²
        # where y is the lateral offset and L is the lookahead distance
        # This comes from the geometry of a circular arc
        if lookahead_distance < 0.01:
            curvature = 0.0
        else:
            curvature = 2.0 * lookahead_y / (lookahead_distance ** 2)

        # Compute angular velocity: ω = v * κ
        # We'll compute the linear velocity first, then scale angular velocity
        
        # Start with desired linear velocity
        linear_vel = self.desired_linear_vel

        # Regulate speed based on curvature (slow down on sharp turns)
        if self.regulate_speed and abs(curvature) > 0.01:
            # Speed scaling factor based on curvature
            # Higher curvature → lower speed
            curvature_factor = 1.0 / (1.0 + abs(curvature) * self.curvature_slow_factor)
            linear_vel = self.desired_linear_vel * curvature_factor
            
            # Clamp to min velocity
            linear_vel = max(self.min_linear_vel, linear_vel)

        # Clamp linear velocity to max
        linear_vel = min(linear_vel, self.max_linear_vel)

        # Compute angular velocity from curvature
        angular_vel = linear_vel * curvature

        # Clamp angular velocity to max
        angular_vel = max(-self.max_angular_vel,
                         min(angular_vel, self.max_angular_vel))

        return linear_vel, angular_vel

    def publish_zero_velocity(self):
        """Publish a zero velocity command to stop the robot."""
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0
        self.cmd_vel_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitController()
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
