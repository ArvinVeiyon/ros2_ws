#!/usr/bin/env python3
"""Nav2 on a SAVED MAP: nav2_forward_flat.yaml + nav2_map_overlay.yaml + map_server.

Same servers as nav2_forward.launch.py plus map_server. Needs map->odom from RTAB-Map localization.
Desk step 1 of the unified AutoNav design (2026-12-24); NOT the rover-nav2 service.

    ros2 launch rover_nav2 nav2_map_nav.launch.py map:=/path/<map>.yaml

The map YAML/PNG is what `rover-map map-get` exports (nav2_map_server format). nogo_mask.yaml must be
beside it (nogo.json -> tools/nogo_mask.py); a map that needs no zones has a nogo.json with zones [].
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('rover_nav2')
    config = os.environ.get('ROVER_NAV2_CONFIG', os.path.join(pkg, 'config'))      # tests: the files beside them, not the installed ones
    flat = os.path.join(config, 'nav2_forward_flat.yaml')
    overlay = os.path.join(config, 'nav2_map_overlay.yaml')

    # A plain {name: value} here loses against the file's `bt_navigator:` section, silently: so it is a file with that section too.
    tree = tempfile.NamedTemporaryFile('w', prefix='nav2_tree_', suffix='.yaml', delete=False)
    tree.write(f"bt_navigator:\n  ros__parameters:\n    default_nav_to_pose_bt_xml: '{os.path.join(config, 'keep_route.xml')}'\n")
    tree.close()

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    common = [{'use_sim_time': use_sim_time}, flat, overlay]
    if os.environ.get('ROVER_NAV2_PIVOT') == '1':              # simulator only: turns on the spot
        common.append(os.path.join(config, 'nav2_map_pivot.yaml'))
    if os.environ.get('ROVER_NAV2_GROUND') == '1':             # simulator only: holes, steps and low obstacles from the Gemini
        common.append(os.path.join(config, 'nav2_map_ground.yaml'))

    # map_server first: the global costmap's static layer waits for /map.
    # The no-go mask comes before the costmaps too. No mask file => bring-up fails: that is wanted.
    managed = ['map_server', 'nogo_mask_server', 'nogo_filter_info', 'controller_server', 'planner_server', 'behavior_server',
               'bt_navigator', 'velocity_smoother']

    return LaunchDescription([
        DeclareLaunchArgument('map', description='nav2 map YAML (rover-map map-get export)'),
        DeclareLaunchArgument('nogo', default_value=PythonExpression(
            ["__import__('os').path.join(__import__('os').path.dirname('", LaunchConfiguration('map'), "'), 'nogo_mask.yaml')"]),
                              description='no-go mask (tools/nogo_mask.py), beside the map'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),

        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=common + [{'yaml_filename': LaunchConfiguration('map')}]),

        Node(package='nav2_map_server', executable='map_server', name='nogo_mask_server', output='screen',
             parameters=common + [{'yaml_filename': LaunchConfiguration('nogo')}]),

        Node(package='nav2_map_server', executable='costmap_filter_info_server', name='nogo_filter_info',
             output='screen', parameters=common),

        Node(package='nav2_controller', executable='controller_server',
             name='controller_server', output='screen', parameters=common,
             remappings=[('cmd_vel', 'cmd_vel_nav')]),

        Node(package='nav2_planner', executable='planner_server',
             name='planner_server', output='screen', parameters=common),

        Node(package='nav2_behaviors', executable='behavior_server',
             name='behavior_server', output='screen', parameters=common),

        Node(package='nav2_bt_navigator', executable='bt_navigator',
             name='bt_navigator', output='screen',
             parameters=common + [tree.name]),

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
