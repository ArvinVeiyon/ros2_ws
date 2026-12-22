#!/usr/bin/env python3
"""One PREVIEW_ONLY request: NDJSON line on stdin -> NDJSON events on stdout. Runs on Terra.

    echo '<request json>' | ros2 run rover_preview preview_request -- \
        --origin-lat 12.90045 --origin-lon 80.2012 --origin-h -80.0 --origin-id site1

The origin MUST be the one projection_node was started with (the service refuses on an
origin_id mismatch). This is the core of the future SSH forced-command helper; the
single-active-request lock and the revocation stream are not in it yet.
Commands nothing: it reads alignment/TF/costmap, publishes the exclusion mask, and calls
the planner-only action.
"""

import argparse
import sys

import rclpy

from .geo import LocalCartesian
from .ros_ports import RosPorts
from .service import PreviewService


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--origin-lat', type=float, required=True)
    ap.add_argument('--origin-lon', type=float, required=True)
    ap.add_argument('--origin-h', type=float, required=True, help='ELLIPSOID height [m]')
    ap.add_argument('--origin-id', required=True)
    ap.add_argument('--plan-deadline', type=float, default=8.0)
    args = ap.parse_args(rclpy.utilities.remove_ros_args(argv if argv is not None else sys.argv)[1:])
    line = sys.stdin.buffer.readline(64 * 1024 + 2)
    rclpy.init()
    node = rclpy.create_node('preview_request')
    try:
        ports = RosPorts(node, plan_deadline_s=args.plan_deadline)
        ports.wait_ready(5.0)                  # latched alignment + costmap + TF arrive (bounded)
        svc = PreviewService(LocalCartesian(args.origin_lat, args.origin_lon, args.origin_h, args.origin_id),
                             ports)
        for ev in svc.run(line):
            sys.stdout.write(ev + '\n')
            sys.stdout.flush()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
