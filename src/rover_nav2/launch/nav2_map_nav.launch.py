#!/usr/bin/env python3
"""Nav2 on a SAVED MAP: nav2_forward_flat.yaml + nav2_map_overlay.yaml + map_server.

Same servers as nav2_forward.launch.py plus map_server. Needs map->odom from RTAB-Map localization.
Desk step 1 of the unified AutoNav design (2026-12-24); NOT the rover-nav2 service.

    ros2 launch rover_nav2 nav2_map_nav.launch.py map:=/path/<map>.yaml

The map YAML/PNG is what `rover-map map-get` exports (nav2_map_server format).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('rover_nav2')
    flat = os.path.join(pkg, 'config', 'nav2_forward_flat.yaml')
    overlay = os.path.join(pkg, 'config', 'nav2_map_overlay.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    common = [{'use_sim_time': use_sim_time}, flat, overlay]

    # map_server first: the global costmap's static layer waits for /map.
    managed = ['map_server', 'controller_server', 'planner_server', 'behavior_server',
               'bt_navigator', 'velocity_smoother']

    return LaunchDescription([
        DeclareLaunchArgument('map', description='nav2 map YAML (rover-map map-get export)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),

        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=common + [{'yaml_filename': LaunchConfiguration('map')}]),

        Node(package='nav2_controller', executable='controller_server',
             name='controller_server', output='screen', parameters=common,
             remappings=[('cmd_vel', 'cmd_vel_nav')]),

        Node(package='nav2_planner', executable='planner_server',
             name='planner_server', output='screen', parameters=common),

        Node(package='nav2_behaviors', executable='behavior_server',
             name='behavior_server', output='screen', parameters=common),

        Node(package='nav2_bt_navigator', executable='bt_navigator',
             name='bt_navigator', output='screen', parameters=common),

        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', output='screen', parameters=common,
             remappings=[('cmd_vel', 'cmd_vel_nav'),
                         ('cmd_vel_smoothed', 'cmd_vel')]),

        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': use_sim_time},
                         {'autostart': autostart},
                         {'node_names': managed}]),
    ])
