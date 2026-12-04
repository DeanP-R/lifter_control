from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', description='Explicit serial device or simulator PTY'),
        Node(package='lifter_comms', executable='lead_screw_node.py',
             parameters=[{'port': LaunchConfiguration('port')}], output='screen'),
    ])
