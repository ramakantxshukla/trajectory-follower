#!/usr/bin/env python3
# =============================================================================
# trajectory_follower.launch.py
# =============================================================================
#
# WHY THIS FILE EXISTS:
#   Single launch file that brings up ONLY the components needed for
#   equation-based trajectory following:
#     1. Nav2 Controller Server (with RPP controller + minimal costmap)
#     2. Nav2 Lifecycle Manager (to activate the controller server)
#     3. Trajectory Generator (produces nav_msgs/Path from equations)
#     4. FollowPath Client (sends the path to controller server)
#
# WHAT IT DOES NOT LAUNCH:
#   - No Planner Server (we generate paths from equations, not from a planner)
#   - No BT Navigator (we send FollowPath directly, no behavior tree)
#   - No AMCL / SLAM (we use the odom frame only, no map)
#   - No Gazebo (the simulated_robot.launch.py already handles that)
#
# HOW TO USE:
#   1. Launch the simulated robot:
#      ros2 launch bumperbot_bringup simulated_robot.launch.py
#   2. Then launch trajectory follower:
#      ros2 launch trajectory_follower trajectory_follower.launch.py
#   3. Change trajectory type:
#      ros2 launch trajectory_follower trajectory_follower.launch.py trajectory_type:=circle
#
# CMD_VEL REMAPPING:
#   The Nav2 controller_server publishes to /cmd_vel by default.
#   The bumperbot diff_drive_controller subscribes to /bumperbot_controller/cmd_vel.
#   We remap the controller_server's output so they connect.
# =============================================================================

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_dir = get_package_share_directory('trajectory_follower')

    # ── Launch arguments ────────────────────────────────────────────────
    use_sim_time = LaunchConfiguration('use_sim_time')
    trajectory_type = LaunchConfiguration('trajectory_type')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use simulation clock')

    trajectory_type_arg = DeclareLaunchArgument(
        'trajectory_type', default_value='line',
        description='Trajectory type: line, circle, ellipse, polynomial, '
                    'sinusoidal, bezier, cubic_spline')

    # ── Config file paths ───────────────────────────────────────────────
    controller_config = os.path.join(pkg_dir, 'config', 'controller_server.yaml')
    trajectory_config = os.path.join(pkg_dir, 'config', 'trajectory_params.yaml')

    # ── Nav2 Controller Server ──────────────────────────────────────────
    # This is the ONLY Nav2 node we need. It loads the RPP controller
    # plugin and exposes the FollowPath action server.
    #
    # NOTE: Controller publishes Twist to /cmd_vel
    # The cmd_vel_relay will convert it to TwistStamped for diff_drive_controller
    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        output='screen',
        parameters=[
            controller_config,
            {'use_sim_time': use_sim_time},
        ],
        remappings=[
            ('odom', '/bumperbot_controller/odom'),
        ],
    )

    # ── Nav2 Lifecycle Manager ──────────────────────────────────────────
    # The controller_server is a lifecycle node. It must be transitioned
    # through: unconfigured → inactive → active. The lifecycle manager
    # does this automatically via the 'autostart' parameter.
    #
    # Why only ['controller_server'] in node_names?
    # We intentionally exclude planner_server, bt_navigator, etc.
    # We only need the controller to follow pre-generated paths.
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_trajectory',
        output='screen',
        parameters=[
            {'node_names': ['controller_server']},
            {'use_sim_time': use_sim_time},
            {'autostart': True},
        ],
    )

    # ── Trajectory Generator ────────────────────────────────────────────
    trajectory_generator = Node(
        package='trajectory_follower',
        executable='trajectory_generator',
        output='screen',
        parameters=[
            trajectory_config,
            {'use_sim_time': use_sim_time},
            {'trajectory_type': trajectory_type},
        ],
    )

    # ── FollowPath Client ───────────────────────────────────────────────
    follow_path_client = Node(
        package='trajectory_follower',
        executable='follow_path_client',
        output='screen',
        parameters=[
            trajectory_config,
            {'use_sim_time': use_sim_time},
        ],
    )

    # ── CMD_VEL Relay ───────────────────────────────────────────────────
    # Converts Twist from controller_server to TwistStamped for diff_drive_controller
    cmd_vel_relay = Node(
        package='trajectory_follower',
        executable='cmd_vel_relay',
        output='screen',
        parameters=[
            {'input_topic': '/cmd_vel'},
            {'output_topic': '/bumperbot_controller/cmd_vel'},
            {'use_sim_time': use_sim_time},
        ],
    )

    return LaunchDescription([
        use_sim_time_arg,
        trajectory_type_arg,
        controller_server,
        lifecycle_manager,
        trajectory_generator,
        follow_path_client,
        cmd_vel_relay,
    ])
