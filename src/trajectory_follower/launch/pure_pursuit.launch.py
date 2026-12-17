#!/usr/bin/env python3
# =============================================================================
# pure_pursuit.launch.py — Launch Pure Pursuit Trajectory Follower
# =============================================================================
#
# This launch file starts the pure pursuit trajectory following system:
#   1. trajectory_generator: Generates paths from equations
#   2. pure_pursuit_controller: Follows the path using pure pursuit
#
# This is a simpler alternative to using Nav2's controller_server.
# No Nav2, no lifecycle management, just direct path following.
#
# USAGE:
#   ros2 launch trajectory_follower pure_pursuit.launch.py
#
#   # With custom trajectory type:
#   ros2 launch trajectory_follower pure_pursuit.launch.py trajectory_type:=circle
#
# AVAILABLE TRAJECTORY TYPES:
#   - line: Straight line
#   - circle: Circular path
#   - ellipse: Elliptical path
#   - polynomial: Polynomial curve
#   - sinusoidal: Sine wave
#   - bezier: Bézier curve
#   - cubic_spline: Cubic spline through waypoints
#
# =============================================================================

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Package directories
    pkg_share = get_package_share_directory('trajectory_follower')
    config_dir = os.path.join(pkg_share, 'config')

    # Configuration files
    trajectory_params = os.path.join(config_dir, 'trajectory_params.yaml')
    pure_pursuit_params = os.path.join(config_dir, 'pure_pursuit_params.yaml')

    # Launch arguments
    trajectory_type_arg = DeclareLaunchArgument(
        'trajectory_type',
        default_value='line',
        description='Type of trajectory to generate (line, circle, ellipse, etc.)'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time from Gazebo'
    )

    # ── Trajectory Generator Node ────────────────────────────────────────
    trajectory_generator = Node(
        package='trajectory_follower',
        executable='trajectory_generator.py',
        name='trajectory_generator',
        output='screen',
        parameters=[
            trajectory_params,
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'trajectory_type': LaunchConfiguration('trajectory_type'),
            }
        ]
    )

    # ── Pure Pursuit Controller Node ─────────────────────────────────────
    pure_pursuit_controller = Node(
        package='trajectory_follower',
        executable='pure_pursuit_controller.py',
        name='pure_pursuit_controller',
        output='screen',
        parameters=[
            pure_pursuit_params,
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }
        ]
    )

    return LaunchDescription([
        trajectory_type_arg,
        use_sim_time_arg,
        trajectory_generator,
        pure_pursuit_controller,
    ])
