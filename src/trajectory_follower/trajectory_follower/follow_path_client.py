#!/usr/bin/env python3
# =============================================================================
# follow_path_client.py — FollowPath Action Client for Nav2 Controller Server
# =============================================================================
#
# WHY THIS FILE EXISTS:
#   Bridges trajectory generation and the Nav2 Controller Server.
#   Subscribes to a Path topic and sends it as a FollowPath action goal.
#
# WHAT IT DOES:
#   - Subscribes to /trajectory (nav_msgs/Path)
#   - Waits for the Nav2 controller_server's FollowPath action server
#   - Sends the path as a FollowPath goal
#   - Monitors feedback (distance remaining, speed)
#   - Publishes tracking error on /tracking_error
#   - Handles goal completion (success, abort, cancel)
#   - If a new path arrives while one is active, cancels the old goal
#     and sends the new one (allows trajectory switching without restart)
#
# HOW IT INTERACTS WITH NAV2:
#   Uses rclpy action client to communicate with controller_server's
#   FollowPath action server. The action server is lifecycle-managed;
#   the lifecycle_manager must activate it before it accepts goals.
#
# ACTION FLOW:
#   1. Client sends FollowPath goal (contains nav_msgs/Path + controller_id)
#   2. Controller server accepts the goal
#   3. Controller server continuously:
#      a. Reads robot pose from TF (odom → base_footprint)
#      b. Finds nearest point on path
#      c. Computes carrot at lookahead distance
#      d. Publishes cmd_vel
#      e. Sends feedback (distance_to_goal, speed)
#   4. Goal checker says "close enough" → result: succeeded
#      OR progress checker times out → result: aborted
#
# CONTROLLER FLOW:
#   The controller_server runs the Regulated Pure Pursuit controller at
#   20 Hz (controller_frequency). Each cycle:
#     - Look up odom → base_footprint transform
#     - Find the closest pose on the path to the robot
#     - Project a "carrot" point at lookahead_dist ahead on the path
#     - Compute curvature from robot pose to carrot
#     - Apply regulated speed scaling based on curvature
#     - Publish Twist on /cmd_vel (remapped to /bumperbot_controller/cmd_vel)
# =============================================================================

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from nav_msgs.msg import Path
from nav2_msgs.action import FollowPath
from std_msgs.msg import Float64


class FollowPathClient(Node):
    """Action client that sends paths to the Nav2 Controller Server.

    Design decision: Why a separate node instead of combining with the generator?
    - Separation of concerns: trajectory math ≠ Nav2 communication
    - You can swap the trajectory source (file, interactive, external planner)
      without touching the action client logic
    - Each node can run at its own rate
    - Easier to debug: you can echo /trajectory independently
    """

    def __init__(self):
        super().__init__('follow_path_client')

        # ── Parameters ──────────────────────────────────────────────────
        self.declare_parameter('path_topic', '/trajectory')
        self.declare_parameter('controller_id', 'FollowPath')
        self.declare_parameter('goal_checker_id', 'general_goal_checker')

        self.path_topic = self.get_parameter('path_topic').value
        self.controller_id = self.get_parameter('controller_id').value
        self.goal_checker_id = self.get_parameter('goal_checker_id').value

        # ── Action client ───────────────────────────────────────────────
        # The action server name is 'follow_path' — this is the Nav2 convention.
        # The controller_server node exposes this action when active.
        self._action_client = ActionClient(self, FollowPath, 'follow_path')

        # ── Subscriber ──────────────────────────────────────────────────
        self.path_sub = self.create_subscription(
            Path, self.path_topic, self.path_callback, 10)

        # ── Publisher for tracking error ────────────────────────────────
        self.tracking_error_pub = self.create_publisher(
            Float64, '/tracking_error', 10)

        # ── State ───────────────────────────────────────────────────────
        self._goal_handle = None
        self._goal_active = False
        self._path_received = False

        self.get_logger().info(
            f"FollowPath client initialized. Subscribing to '{self.path_topic}'. "
            f"Waiting for controller_server action server...")

    def path_callback(self, msg: Path):
        """Called when a new path is received on /trajectory.

        If a goal is currently active, we cancel it first and then send
        the new path. This allows trajectory switching at runtime.
        """
        if len(msg.poses) < 2:
            self.get_logger().warn('Received path with < 2 poses, ignoring')
            return

        # Only send once per unique path (avoid resending on every publish cycle)
        if self._path_received and self._goal_active:
            return

        self._path_received = True
        self.get_logger().info(
            f'Received path with {len(msg.poses)} poses, '
            f'frame_id={msg.header.frame_id}')

        if self._goal_active and self._goal_handle is not None:
            self.get_logger().info('Cancelling previous goal before sending new path')
            self._goal_handle.cancel_goal_async()
            self._goal_active = False

        self.send_goal(msg)

    def send_goal(self, path: Path):
        """Send a FollowPath goal to the Nav2 Controller Server."""
        # Wait for the action server (it may take a moment after lifecycle activation)
        if not self._action_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error(
                'FollowPath action server not available! '
                'Is controller_server running and activated?')
            self._path_received = False
            return

        # Build the goal
        goal_msg = FollowPath.Goal()
        goal_msg.path = path
        goal_msg.controller_id = self.controller_id
        goal_msg.goal_checker_id = self.goal_checker_id

        self.get_logger().info(
            f'Sending FollowPath goal: {len(path.poses)} poses, '
            f'controller={self.controller_id}')

        # Send goal with feedback callback
        send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        """Called when the action server responds to our goal request."""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal was REJECTED by the controller server')
            self._goal_active = False
            self._path_received = False
            return

        self.get_logger().info('Goal ACCEPTED by controller server — robot is moving')
        self._goal_handle = goal_handle
        self._goal_active = True

        # Get the result asynchronously
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def feedback_callback(self, feedback_msg):
        """Called periodically by the controller server with progress info.

        The feedback contains:
        - distance_to_goal: remaining distance to the final pose
        - speed: current robot speed

        We publish the distance as tracking error for RViz visualization.
        """
        feedback = feedback_msg.feedback
        distance = feedback.distance_to_goal
        speed = feedback.speed

        # Publish tracking error
        error_msg = Float64()
        error_msg.data = distance
        self.tracking_error_pub.publish(error_msg)

        self.get_logger().debug(
            f'Feedback: distance_to_goal={distance:.3f} m, speed={speed:.3f} m/s')

    def result_callback(self, future):
        """Called when the FollowPath action completes."""
        result = future.result()
        status = result.status

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('🎯 Goal SUCCEEDED — trajectory completed!')
        elif status == GoalStatus.STATUS_ABORTED:
            self.get_logger().error('Goal ABORTED by controller server')
        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warn('Goal was CANCELED')
        else:
            self.get_logger().warn(f'Goal finished with status: {status}')

        self._goal_active = False
        self._path_received = False
        self._goal_handle = None


def main(args=None):
    rclpy.init(args=args)
    node = FollowPathClient()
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
