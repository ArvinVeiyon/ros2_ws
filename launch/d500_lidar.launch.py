"""LDROBOT D500 kit (STL-19P lidar, LD19 protocol) -> LaserScan on /scan_lidar.

Runs on ROZ-NAV2 (10.10.10.11), the lidar's USB host.

    ros2 launch ~/ros2_ws/launch/d500_lidar.launch.py
    ros2 launch ~/ros2_ws/launch/d500_lidar.launch.py port:=/dev/ttyUSB1

The driver publishes /scan_lidar_raw; tools/scan_self_filter.py blanks the returns that land on
the rover itself (two mast pillars + GPS antenna behind the lidar) and publishes /scan_lidar.
Nav2 (nav2_forward_flat.yaml) uses /scan_lidar as a second obstacle source beside the camera.
NOT /scan: /scan belongs to rover-scan (depth -> scan) and is what the AutoNav collision reflex
reads. Moving the reflex onto the lidar is a separate, deliberate step.

MOUNT TF (2026-12-20). The lidar sits on top of the Gemini 336L, at its front edge.
  yaw -90 -- lidar 0 deg faces the rover RIGHT; rover front = lidar ~90 deg (CCW). From the camera:
             the lidar profile rotated 90 deg matches the depth image at lidar height (0.08 m).
             The 12-20 book test agrees once read right: the FRONT book went in during the 4 s
             baseline (never flagged); right/back/left were seen at 355/265/182 deg.
             (An earlier 'yaw 0' was a misreading of that test.)
  x, y    -- the camera lens position, live since 2026-12-19 (depth_to_scan.launch.py:
             0.331, +0.0475); the lidar is mounted on the camera.
  z 0.37  -- ESTIMATE: camera lens 0.332 + camera body + lidar base to its scan window
             (~0.04). For a planar scan this only shifts obstacle-height filtering; refine
             from data later.
base_link = ground level, midway between the axles, centreline
(see depth_to_scan.launch.py).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        # By id: after a USB drop on 2026-12-26 the lidar came back as ttyUSB1 and ttyUSB0 no longer existed.
        DeclareLaunchArgument('port', default_value='/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'),
        DeclareLaunchArgument('topic', default_value='scan_lidar_raw'),
        DeclareLaunchArgument('frame_id', default_value='lidar_link'),
        DeclareLaunchArgument('publish_tf', default_value='true'),
        DeclareLaunchArgument('x', default_value='0.331'),
        DeclareLaunchArgument('y', default_value='0.0475'),
        DeclareLaunchArgument('z', default_value='0.37'),
        DeclareLaunchArgument('yaw', default_value='-1.5708'),
    ]

    # Every child is essential: if one exits, end the whole launch so systemd (Restart=always)
    # restarts the unit. Otherwise a dead driver left the service "active" with no scans, and
    # the AutoNav reflex blocked forward until a manual restart (review finding 13, 2026-12-21).
    lidar = Node(
        on_exit=Shutdown(reason='d500_lidar driver exited'),
        package='ldlidar_stl_ros2',
        executable='ldlidar_stl_ros2_node',
        name='d500_lidar',
        output='screen',
        parameters=[{
            'product_name': 'LDLiDAR_LD19',   # STL-19P speaks the LD19 protocol
            'topic_name': LaunchConfiguration('topic'),
            'frame_id': LaunchConfiguration('frame_id'),
            'port_name': LaunchConfiguration('port'),
            'port_baudrate': 230400,
            'laser_scan_dir': True,           # counter-clockwise = REP-103
            'enable_angle_crop_func': False,  # set once we know what the mount occludes
            'angle_crop_min': 135.0,
            'angle_crop_max': 225.0,
        }],
    )

    tf = Node(
        on_exit=Shutdown(reason='lidar static TF exited'),
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_lidar_link',
        condition=IfCondition(LaunchConfiguration('publish_tf')),
        arguments=[
            '--x', LaunchConfiguration('x'),
            '--y', LaunchConfiguration('y'),
            '--z', LaunchConfiguration('z'),
            '--yaw', LaunchConfiguration('yaw'),
            '--frame-id', 'base_link',
            '--child-frame-id', LaunchConfiguration('frame_id'),
        ],
    )

    # Same pose values as the static TF above, passed in so the filter needs no TF lookup.
    self_filter = ExecuteProcess(
        on_exit=Shutdown(reason='scan_self_filter exited'),
        cmd=['python3', '/home/roz/ros2_ws/tools/scan_self_filter.py', '--ros-args',
             '-p', ['input:=/', LaunchConfiguration('topic')],
             '-p', 'output:=/scan_lidar',
             '-p', ['lidar_x:=', LaunchConfiguration('x')],
             '-p', ['lidar_y:=', LaunchConfiguration('y')],
             '-p', ['lidar_yaw:=', LaunchConfiguration('yaw')]],
        name='scan_self_filter',
        output='screen',
    )

    return LaunchDescription(args + [lidar, tf, self_filter])
