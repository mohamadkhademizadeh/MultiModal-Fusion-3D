from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(package='mm_fusion', executable='fusion', output='screen',
             parameters=['configs/fusion.yaml']),
    ])
