#!/usr/bin/env python3
"""Bring up the MOTION-FREE route preview planner (config/nav2_preview.yaml).

Planner only: planner_server + its lifecycle manager, in the `preview`
namespace. There is no controller, bt_navigator, behavior_server or velocity
smoother, so nothing started here can publish /cmd_vel. Safe beside the live
rover-nav2 (different node and action names).

Needs TF map -> base_link. Live, that is the GPS->ENU projection node (map ->
odom) plus rover-odometry (odom -> base_link). For offline fixtures only:

    ros2 launch rover_nav2 nav2_preview.launch.py fixture_map_tf:=true

which publishes an IDENTITY map -> odom. Never use it beside a real map -> odom
publisher -- two parents for odom breaks TF for everyone on the domain.

Ask for a route (no motion):
    ros2 action send_goal /preview/compute_path_to_pose \
        nav2_msgs/action/ComputePathToPose "{goal: {header: {frame_id: map}, ...}}"
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('rover_nav2')
    default_params = os.path.join(pkg, 'config', 'nav2_preview.yaml')

    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    fixture_map_tf = LaunchConfiguration('fixture_map_tf')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='Preview planner parameter file'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('fixture_map_tf', default_value='false',
                              description='OFFLINE FIXTURES ONLY: identity map -> odom'),

        Node(package='nav2_planner', executable='planner_server',
             name='planner_server', namespace='preview', output='screen',
             parameters=[params_file, {'use_sim_time': use_sim_time}]),

        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_preview', namespace='preview', output='screen',
             parameters=[{'use_sim_time': use_sim_time},
                         {'autostart': True},
                         {'node_names': ['planner_server']}]),

        Node(package='tf2_ros', executable='static_transform_publisher',
             name='preview_fixture_map_odom', output='screen',
             condition=IfCondition(fixture_map_tf),
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom']),
    ])
