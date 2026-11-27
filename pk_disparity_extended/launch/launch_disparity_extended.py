from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import os

def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('pk_disparity_extended'),
        'config',
        'parameters.yaml',
    )
    return LaunchDescription([
        Node(
            package='pk_disparity_extended',
            executable='pk_disparity_extended_node',
            name='reactive_node',
            parameters=[config],
        )
    ])