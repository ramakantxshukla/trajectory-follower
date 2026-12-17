import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time from Gazebo'
    )

    use_sim_time = LaunchConfiguration("use_sim_time")

    trajectory_follower_urdf_path = get_package_share_directory("trajectory_follower")

    model_arg = DeclareLaunchArgument(name="model", default_value=os.path.join(
                                        trajectory_follower_urdf_path, "urdf", "trajectory_follower.urdf.xacro"
                                        ),
                                      description="Absolute path to robot urdf file")

    robot_description = ParameterValue(Command(["xacro ", LaunchConfiguration("model")]),
                                       value_type=str)

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}]
    )

    joint_states_to_odom = Node(
        package='trajectory_follower',
        executable='joint_states_to_odom.py',
        name='joint_states_to_odom_node',
        output='screen',
        parameters=[
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }
        ]
    )


    return LaunchDescription([
        use_sim_time_arg,
        joint_states_to_odom,
        model_arg,
        robot_state_publisher_node,
    ])