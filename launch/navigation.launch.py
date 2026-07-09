"""UWB ranging -> position -> map fusion with the camera's point cloud."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory('navigation')
    uwb_config = os.path.join(share_dir, 'config', 'uwb_anchors.yaml')

    return LaunchDescription([
        Node(
            package='navigation',
            executable='uwb_ranging_node',
            name='uwb_ranging_node',
            parameters=[uwb_config],
            output='screen',
        ),
        Node(
            package='navigation',
            executable='trilateration_node',
            name='trilateration_node',
            parameters=[uwb_config],
            output='screen',
        ),
        Node(
            package='navigation',
            executable='map_fusion_node',
            name='map_fusion_node',
            output='screen',
        ),
    ])
