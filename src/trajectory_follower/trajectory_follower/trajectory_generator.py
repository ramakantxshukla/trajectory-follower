#!/usr/bin/env python3
# =============================================================================
# trajectory_generator.py — Generates nav_msgs/Path from math equations
# =============================================================================
#
# WHY THIS FILE EXISTS:
#   This node converts mathematical equations into discrete nav_msgs/Path
#   messages. It is the "source" of all trajectories in the system.
#
# WHAT IT DOES:
#   - Reads trajectory parameters (type, size, resolution) from ROS params
#   - Samples the selected equation into discrete (x, y) points
#   - Computes heading (yaw) from the path tangent at each point:
#       theta = atan2(y[i+1] - y[i], x[i+1] - x[i])
#   - Converts yaw to quaternion
#   - Publishes nav_msgs/Path on /trajectory
#   - Publishes visualization_msgs/MarkerArray on /trajectory_markers
#
# HOW IT INTERACTS WITH NAV2:
#   It doesn't — directly. It produces a Path in the "odom" frame that
#   the follow_path_client subscribes to and sends to the Controller Server.
#   This decoupling means you can replace this node with any other path source.
#
# MESSAGE FLOW:
#   trajectory_generator --[/trajectory]--> follow_path_client
#   trajectory_generator --[/trajectory_markers]--> RViz
#
# TF FLOW:
#   This node does NOT use TF. It generates geometry in the odom frame.
# =============================================================================

import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped, Quaternion
from visualization_msgs.msg import MarkerArray, Marker


def yaw_to_quaternion(yaw: float) -> Quaternion:
    """Convert a yaw angle (radians) to a geometry_msgs Quaternion.

    Uses the formula for rotation about the Z axis only (roll=0, pitch=0).
    This avoids importing tf2 just for this simple conversion.
    """
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class TrajectoryGenerator(Node):
    """Generates mathematical trajectories and publishes them as nav_msgs/Path.

    Supported trajectory types:
        - line:         Straight line along a given angle
        - circle:       Parametric circle
        - ellipse:      Parametric ellipse (Ramanujan perimeter approximation)
        - polynomial:   y = c0 + c1*x + c2*x^2 + ...
        - sinusoidal:   y = A * sin(f*x + phase)
        - bezier:       General Bézier curve (De Casteljau's algorithm)
        - cubic_spline: Natural cubic spline through waypoints (C2 continuity)
    """

    def __init__(self):
        super().__init__('trajectory_generator')

        # ── Declare all parameters ──────────────────────────────────────
        self.declare_parameter('trajectory_type', 'line')
        self.declare_parameter('sampling_distance', 0.05)
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('start_x', 0.0)
        self.declare_parameter('start_y', 0.0)
        self.declare_parameter('publish_rate', 1.0)
        self.declare_parameter('publish_markers', True)
        self.declare_parameter('odom_topic', '/bumperbot_controller/odom')
        self.declare_parameter('use_current_pose', True)  # offset trajectory to robot's pose

        # Line
        self.declare_parameter('line_length', 3.0)
        self.declare_parameter('line_angle', 0.0)

        # Circle
        self.declare_parameter('circle_radius', 1.5)
        self.declare_parameter('circle_center_x', 0.0)
        self.declare_parameter('circle_center_y', 1.5)

        # Ellipse
        self.declare_parameter('ellipse_a', 2.0)
        self.declare_parameter('ellipse_b', 1.0)
        self.declare_parameter('ellipse_center_x', 0.0)
        self.declare_parameter('ellipse_center_y', 0.0)

        # Polynomial: y = c0 + c1*x + c2*x^2 + c3*x^3
        self.declare_parameter('poly_coefficients', [0.0, 0.0, 1.0, 0.0])
        self.declare_parameter('poly_x_start', -2.0)
        self.declare_parameter('poly_x_end', 2.0)

        # Sinusoidal: y = amplitude * sin(frequency * x + phase)
        self.declare_parameter('sin_amplitude', 1.0)
        self.declare_parameter('sin_frequency', 1.0)
        self.declare_parameter('sin_phase', 0.0)
        self.declare_parameter('sin_x_start', 0.0)
        self.declare_parameter('sin_x_end', 6.28)

        # Bézier control points
        self.declare_parameter('bezier_control_points_x', [0.0, 1.0, 2.0, 3.0])
        self.declare_parameter('bezier_control_points_y', [0.0, 2.0, -1.0, 1.0])

        # Cubic spline waypoints
        self.declare_parameter('spline_points_x', [0.0, 1.0, 2.0, 3.0, 4.0])
        self.declare_parameter('spline_points_y', [0.0, 1.0, 0.0, -1.0, 0.0])

        # ── Read parameters ─────────────────────────────────────────────
        self._read_parameters()

        # ── Robot pose from odometry ────────────────────────────────────
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.odom_received = False
        self.use_current_pose = self.get_parameter('use_current_pose').value
        self.odom_topic = self.get_parameter('odom_topic').value

        # Subscribe to odometry to know robot's current pose
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self._odom_callback, 10)

        # ── Publishers ──────────────────────────────────────────────────
        self.path_pub = self.create_publisher(Path, '/trajectory', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/trajectory_markers', 10)

        # ── Timer ───────────────────────────────────────────────────────
        if self.publish_rate > 0.0:
            period = 1.0 / self.publish_rate
            self.timer = self.create_timer(period, self.publish_trajectory)
        else:
            # One-shot after 2s delay for subscriber discovery
            self.timer = self.create_timer(2.0, self._one_shot)

        self.get_logger().info(
            f"Trajectory Generator initialized: type='{self.trajectory_type}', "
            f"sampling={self.sampling_distance:.3f} m, frame='{self.frame_id}'")

    def _read_parameters(self):
        """Read all parameters from the parameter server."""
        self.trajectory_type = self.get_parameter('trajectory_type').value
        self.sampling_distance = self.get_parameter('sampling_distance').value
        self.frame_id = self.get_parameter('frame_id').value
        self.start_x = self.get_parameter('start_x').value
        self.start_y = self.get_parameter('start_y').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.do_publish_markers = self.get_parameter('publish_markers').value

        self.line_length = self.get_parameter('line_length').value
        self.line_angle = self.get_parameter('line_angle').value

        self.circle_radius = self.get_parameter('circle_radius').value
        self.circle_center_x = self.get_parameter('circle_center_x').value
        self.circle_center_y = self.get_parameter('circle_center_y').value

        self.ellipse_a = self.get_parameter('ellipse_a').value
        self.ellipse_b = self.get_parameter('ellipse_b').value
        self.ellipse_center_x = self.get_parameter('ellipse_center_x').value
        self.ellipse_center_y = self.get_parameter('ellipse_center_y').value

        self.poly_coefficients = list(self.get_parameter('poly_coefficients').value)
        self.poly_x_start = self.get_parameter('poly_x_start').value
        self.poly_x_end = self.get_parameter('poly_x_end').value

        self.sin_amplitude = self.get_parameter('sin_amplitude').value
        self.sin_frequency = self.get_parameter('sin_frequency').value
        self.sin_phase = self.get_parameter('sin_phase').value
        self.sin_x_start = self.get_parameter('sin_x_start').value
        self.sin_x_end = self.get_parameter('sin_x_end').value

        self.bezier_cx = list(self.get_parameter('bezier_control_points_x').value)
        self.bezier_cy = list(self.get_parameter('bezier_control_points_y').value)

        self.spline_px = list(self.get_parameter('spline_points_x').value)
        self.spline_py = list(self.get_parameter('spline_points_y').value)

    def _one_shot(self):
        """Publish once then cancel the timer."""
        self.publish_trajectory()
        self.timer.cancel()

    def _odom_callback(self, msg: Odometry):
        """Update robot's current pose from odometry.

        We extract x, y, and yaw from the odom message. On the first
        received message, we use this as the trajectory start position
        (if use_current_pose is True). This ensures the path begins
        exactly where the robot is.
        """
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        # Extract yaw from quaternion
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny_cosp, cosy_cosp)

        if not self.odom_received:
            self.odom_received = True
            if self.use_current_pose:
                self.start_x = self.robot_x
                self.start_y = self.robot_y
                self.get_logger().info(
                    f'Using robot pose as start: ({self.start_x:.3f}, {self.start_y:.3f}), '
                    f'yaw={self.robot_yaw:.3f} rad')

    # ═════════════════════════════════════════════════════════════════════
    # Main publish callback
    # ═════════════════════════════════════════════════════════════════════
    def publish_trajectory(self):
        """Generate the selected trajectory and publish it."""
        if self.use_current_pose and not self.odom_received:
            self.get_logger().warn(
                f'Waiting for odometry on {self.odom_topic}...',
                throttle_duration_sec=5.0)
            return
        generators = {
            'line': self.generate_line,
            'circle': self.generate_circle,
            'ellipse': self.generate_ellipse,
            'polynomial': self.generate_polynomial,
            'sinusoidal': self.generate_sinusoidal,
            'bezier': self.generate_bezier,
            'cubic_spline': self.generate_cubic_spline,
        }

        gen_func = generators.get(self.trajectory_type)
        if gen_func is None:
            self.get_logger().error(f"Unknown trajectory type: '{self.trajectory_type}'")
            return

        points = gen_func()
        if len(points) < 2:
            self.get_logger().warn('Trajectory has fewer than 2 points, skipping')
            return

        path = self.points_to_path(points)
        self.path_pub.publish(path)

        if self.do_publish_markers:
            self.publish_markers(path)

        self.get_logger().debug(f'Published trajectory with {len(path.poses)} poses')

    # ═════════════════════════════════════════════════════════════════════
    # Trajectory generators — each returns list of (x, y) tuples
    # ═════════════════════════════════════════════════════════════════════

    def generate_line(self):
        """Straight line from (start_x, start_y) along line_angle."""
        points = []
        num = int(self.line_length / self.sampling_distance) + 1
        for i in range(num):
            d = i * self.sampling_distance
            x = self.start_x + d * math.cos(self.line_angle)
            y = self.start_y + d * math.sin(self.line_angle)
            points.append((x, y))
        return points

    def generate_circle(self):
        """Parametric circle: x = cx + r*cos(t), y = cy + r*sin(t)."""
        circumference = 2.0 * math.pi * self.circle_radius
        num = int(circumference / self.sampling_distance) + 1
        cx = self.start_x + self.circle_center_x
        cy = self.start_y + self.circle_center_y
        theta_start = math.atan2(self.start_y - cy, self.start_x - cx)

        points = []
        for i in range(num):  # Don't close the loop - last point should be just before start
            t = theta_start + (2.0 * math.pi * i) / num
            x = cx + self.circle_radius * math.cos(t)
            y = cy + self.circle_radius * math.sin(t)
            points.append((x, y))
        return points

    def generate_ellipse(self):
        """Parametric ellipse: x = cx + a*cos(t), y = cy + b*sin(t)."""
        a, b = self.ellipse_a, self.ellipse_b
        # Ramanujan approximation for perimeter
        h = ((a - b) / (a + b)) ** 2
        perimeter = math.pi * (a + b) * (1.0 + 3.0 * h / (10.0 + math.sqrt(4.0 - 3.0 * h)))
        num = int(perimeter / self.sampling_distance) + 1
        cx = self.start_x + self.ellipse_center_x
        cy = self.start_y + self.ellipse_center_y

        points = []
        # Start from angle π (leftmost point) so ellipse goes forward from robot
        for i in range(num):  # Don't close the loop
            t = math.pi + (2.0 * math.pi * i) / num
            x = cx + a * math.cos(t)
            y = cy + b * math.sin(t)
            points.append((x, y))
        return points
        return points

    def generate_polynomial(self):
        """Polynomial y = c0 + c1*x + c2*x^2 + ... with adaptive arc-length sampling.
        
        Generates from x=0 forward (positive x direction) to ensure path goes forward.
        """
        coeffs = self.poly_coefficients
        points = []
        # Start from 0 and go forward to ensure positive x direction
        x = 0.0
        x_end = abs(self.poly_x_end - self.poly_x_start)

        while x <= x_end:
            y = sum(c * x**i for i, c in enumerate(coeffs))
            points.append((self.start_x + x, self.start_y + y))

            # dy/dx for adaptive step
            dydx = sum(i * c * x**(i - 1) for i, c in enumerate(coeffs) if i > 0)
            dx = self.sampling_distance / math.sqrt(1.0 + dydx * dydx)
            x += dx

        return points

    def generate_sinusoidal(self):
        """y = A * sin(f*x + phase) with adaptive arc-length sampling.
        
        Generates from x=0 forward to ensure path goes forward from robot.
        """
        points = []
        # Start from 0 and go forward
        x = 0.0
        x_end = abs(self.sin_x_end - self.sin_x_start)

        while x <= x_end:
            y = self.sin_amplitude * math.sin(self.sin_frequency * x + self.sin_phase)
            points.append((self.start_x + x, self.start_y + y))

            dydx = (self.sin_amplitude * self.sin_frequency *
                     math.cos(self.sin_frequency * x + self.sin_phase))
            dx = self.sampling_distance / math.sqrt(1.0 + dydx * dydx)
            x += dx

        return points

    def generate_bezier(self):
        """General Bézier curve using De Casteljau's algorithm.

        Why De Casteljau instead of the Bernstein polynomial form?
        - Numerically stable for high-degree curves
        - Works for any number of control points (not just cubic)
        - Simple recursive structure
        """
        cx = self.bezier_cx
        cy = self.bezier_cy
        n = min(len(cx), len(cy))
        if n < 2:
            self.get_logger().error('Bézier needs at least 2 control points')
            return []

        # Estimate curve length from control polygon
        poly_len = sum(
            math.sqrt((cx[i] - cx[i-1])**2 + (cy[i] - cy[i-1])**2)
            for i in range(1, n))
        num = max(10, int(poly_len / self.sampling_distance))

        points = []
        for i in range(num + 1):
            t = i / num
            # De Casteljau
            bx = list(cx[:n])
            by = list(cy[:n])
            for k in range(1, n):
                for j in range(n - k):
                    bx[j] = (1.0 - t) * bx[j] + t * bx[j + 1]
                    by[j] = (1.0 - t) * by[j] + t * by[j + 1]
            points.append((self.start_x + bx[0], self.start_y + by[0]))

        return points

    def generate_cubic_spline(self):
        """Natural cubic spline through waypoints with C2 continuity.

        Why natural cubic spline?
        - Passes exactly through all waypoints (interpolation, not approximation)
        - C2 continuous: position, velocity, and acceleration are all smooth
        - Natural boundary conditions (zero second derivative at endpoints)
          are the safest default for robot trajectories

        The spline is parameterized by cumulative chord length so that
        sampling_distance produces roughly uniform spacing in world coordinates.
        """
        px = self.spline_px
        py = self.spline_py
        n = min(len(px), len(py))
        if n < 2:
            self.get_logger().error('Cubic spline needs at least 2 waypoints')
            return []

        # Parameterize by cumulative chord length
        t_knots = [0.0]
        for i in range(1, n):
            dx = px[i] - px[i-1]
            dy = py[i] - py[i-1]
            t_knots.append(t_knots[-1] + math.sqrt(dx*dx + dy*dy))

        def solve_natural_spline(vals):
            """Solve for natural cubic spline coefficients.

            Returns (a, b, c, d) where for segment i:
              S(t) = a[i] + b[i]*(t-ti) + c[i]*(t-ti)^2 + d[i]*(t-ti)^3
            """
            m = len(vals)
            h = [t_knots[i+1] - t_knots[i] for i in range(m - 1)]
            a = list(vals)

            # Tridiagonal system for c coefficients
            alpha = [0.0] * m
            for i in range(1, m - 1):
                alpha[i] = ((3.0/h[i]) * (a[i+1] - a[i]) -
                            (3.0/h[i-1]) * (a[i] - a[i-1]))

            l = [0.0] * m
            mu = [0.0] * m
            z = [0.0] * m
            l[0] = 1.0

            for i in range(1, m - 1):
                l[i] = 2.0 * (t_knots[i+1] - t_knots[i-1]) - h[i-1] * mu[i-1]
                mu[i] = h[i] / l[i]
                z[i] = (alpha[i] - h[i-1] * z[i-1]) / l[i]

            l[m-1] = 1.0
            c = [0.0] * m

            # Back substitution
            for j in range(m - 2, -1, -1):
                c[j] = z[j] - mu[j] * c[j+1]

            b = [0.0] * (m - 1)
            d = [0.0] * (m - 1)
            for i in range(m - 1):
                b[i] = (a[i+1] - a[i]) / h[i] - h[i] * (c[i+1] + 2.0*c[i]) / 3.0
                d[i] = (c[i+1] - c[i]) / (3.0 * h[i])

            return a, b, c[:-1], d

        ax, bx, cx_coeff, dx_coeff = solve_natural_spline(list(px[:n]))
        ay, by, cy_coeff, dy_coeff = solve_natural_spline(list(py[:n]))

        # Sample the spline
        total_length = t_knots[-1]
        num = max(10, int(total_length / self.sampling_distance))

        points = []
        for i in range(num + 1):
            t = total_length * i / num
            # Find segment
            seg = 0
            for k in range(n - 2):
                if t >= t_knots[k + 1]:
                    seg = k + 1

            dt = t - t_knots[seg]
            x = ax[seg] + bx[seg]*dt + cx_coeff[seg]*dt**2 + dx_coeff[seg]*dt**3
            y = ay[seg] + by[seg]*dt + cy_coeff[seg]*dt**2 + dy_coeff[seg]*dt**3
            points.append((self.start_x + x, self.start_y + y))

        return points

    # ═════════════════════════════════════════════════════════════════════
    # Convert 2D points to Path with tangent-based orientation
    # ═════════════════════════════════════════════════════════════════════

    def points_to_path(self, points):
        """Convert list of (x, y) tuples to nav_msgs/Path.

        Orientation is computed from the tangent between consecutive points:
            theta = atan2(y[i+1] - y[i], x[i+1] - x[i])
        The last point uses the same heading as the previous segment.
        """
        path = Path()
        path.header.frame_id = self.frame_id
        path.header.stamp = self.get_clock().now().to_msg()

        for i, (x, y) in enumerate(points):
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.0

            if i < len(points) - 1:
                dx = points[i+1][0] - x
                dy = points[i+1][1] - y
                yaw = math.atan2(dy, dx)
            elif len(points) >= 2:
                dx = x - points[i-1][0]
                dy = y - points[i-1][1]
                yaw = math.atan2(dy, dx)
            else:
                yaw = 0.0

            pose.pose.orientation = yaw_to_quaternion(yaw)
            path.poses.append(pose)

        return path

    # ═════════════════════════════════════════════════════════════════════
    # Visualization markers for RViz
    # ═════════════════════════════════════════════════════════════════════

    def publish_markers(self, path):
        """Publish MarkerArray with trajectory line, start, and end points."""
        markers = MarkerArray()

        # Line strip
        line = Marker()
        line.header = path.header
        line.ns = 'trajectory'
        line.id = 0
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.scale.x = 0.02
        line.color.g = 1.0
        line.color.a = 1.0
        line.pose.orientation.w = 1.0
        line.points = [p.pose.position for p in path.poses]
        markers.markers.append(line)

        if path.poses:
            # Start point (blue sphere)
            start = Marker()
            start.header = path.header
            start.ns = 'trajectory'
            start.id = 1
            start.type = Marker.SPHERE
            start.action = Marker.ADD
            start.pose = path.poses[0].pose
            start.scale.x = start.scale.y = start.scale.z = 0.1
            start.color.b = 1.0
            start.color.a = 1.0
            markers.markers.append(start)

            # End point (red sphere)
            end = Marker()
            end.header = path.header
            end.ns = 'trajectory'
            end.id = 2
            end.type = Marker.SPHERE
            end.action = Marker.ADD
            end.pose = path.poses[-1].pose
            end.scale.x = end.scale.y = end.scale.z = 0.1
            end.color.r = 1.0
            end.color.a = 1.0
            markers.markers.append(end)

        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryGenerator()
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
