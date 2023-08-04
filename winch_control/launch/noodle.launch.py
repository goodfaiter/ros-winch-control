from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument

import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    teleop_params = os.path.join(get_package_share_directory('winch_control'),'launch','noodle.config.yaml')

    teleop_node = Node(
            package='teleop_twist_joy',
            executable='teleop_node',
            name='teleop_node',
            parameters=[teleop_params],
            remappings=[('/cmd_vel','/diff_drive_controller/cmd_vel_unstamped')]
         )

    winch_control_node = Node(
            package='winch_control',
            executable='winch_control_node',
            name='winch_control_node'
         )

    tendon_length_node = Node(
            package='winch_control',
            executable='tendon_length_node',
            name='tendon_length_node'
         )

    nodes = [
        teleop_node,
        winch_control_node,
        tendon_length_node
    ]

    return LaunchDescription(nodes)



