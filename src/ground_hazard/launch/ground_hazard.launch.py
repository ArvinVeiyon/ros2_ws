import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('ground_hazard'),
                       'config', 'ground_hazard.yaml')
    return LaunchDescription([
        Node(package='ground_hazard', executable='ground_hazard_node',
             name='ground_hazard', parameters=[cfg], output='screen'),
    ])
