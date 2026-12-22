#!/usr/bin/env python3
"""Offline helper: /camera/color/image_raw/compressed (JPEG) -> /camera/color/image_raw (rgb8).

For replaying a `field_record.sh --images` bag into RTAB-Map: the bag stores colour as JPEG
(~1 GB/min instead of ~2) and compressed_image_transport is not installed here (ROZ-NAV2 has
no internet). Header (stamp, frame_id) is copied unchanged so RGB/depth sync is untouched.
Offline only: refuses unless ROS_DOMAIN_ID=42 + LOCALHOST (a live camera publishes the same name).
"""
import os
import sys

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image


class JpegToRaw(Node):
    def __init__(self):
        super().__init__('jpeg_to_raw')
        self.pub = self.create_publisher(Image, '/camera/color/image_raw', 10)
        self.create_subscription(CompressedImage, '/camera/color/image_raw/compressed', self.on_jpeg, 10)
        self.n = 0

    def on_jpeg(self, m):
        bgr = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            self.get_logger().error('undecodable frame dropped')
            return
        out = Image(header=m.header, height=bgr.shape[0], width=bgr.shape[1], encoding='rgb8',
                    is_bigendian=0, step=bgr.shape[1] * 3)
        out.data = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB).tobytes()
        self.pub.publish(out)
        self.n += 1


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '42' or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        sys.exit('REFUSED: offline only (ROS_DOMAIN_ID=42, ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)')
    rclpy.init()
    n = JpegToRaw()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        n.get_logger().info(f'{n.n} frames converted')
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
