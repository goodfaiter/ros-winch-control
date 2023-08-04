from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    tendon1_file_path_arg = DeclareLaunchArgument('tendon1_file_path', default_value='/colcon_ws/src/winch_control/config/tmp/tendon1_length.yaml')
    tendon2_file_path_arg = DeclareLaunchArgument('tendon2_file_path', default_value='/colcon_ws/src/winch_control/config/tmp/tendon2_length.yaml')

    teleop_params = os.path.join(get_package_share_directory('winch_control'),'config','noodle.config.yaml')

    teleop_node = Node(
            package='teleop_twist_joy',
            executable='teleop_node',
            name='teleop_node',
            parameters=[teleop_params],
            remappings=[('/cmd_vel','/diff_drive_controller/cmd_vel_unstamped')]
         )

    # winch_control_node = Node(
    #         package='winch_control',
    #         executable='winch_control_node',
    #         name='winch_control_node'
    #      )

    tendon_length_node_1 = Node(
            package='winch_control',
            executable='tendon_length_node',
            name='tendon_length_node_1',
            parameters=[
                {'file_path': LaunchConfiguration('tendon1_file_path')},
                {'encoder_topic': '/encoder/at_0x42/deg'},
            ]    
         )

    tendon_length_node_2 = Node(
            package='winch_control',
            executable='tendon_length_node',
            name='tendon_length_node_2',
            parameters=[
                {'file_path': LaunchConfiguration('tendon2_file_path')},
                {'encoder_topic': '/encoder/at_0x44/deg'}
            ]
         )


    tendon_controller_node = Node(
            package='winch_control',
            executable='tendon_controller_node',
            name='tendon_controller_node'
         )


    nodes = [
        teleop_node,
        # winch_control_node,
        tendon_length_node_1,
        tendon_length_node_2,
        tendon_controller_node
    ]

    return LaunchDescription([
        tendon1_file_path_arg,
        tendon2_file_path_arg,
    ] + nodes)



