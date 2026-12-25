#!/usr/bin/env python3
"""rover-map map-get — the exporter half. Runs on ROZ-NAV2 (fed over SSH stdin by rover_map.py).

    python3 - <map.db> <out_dir>     ->  <out_dir>/<name>.png + <name>.yaml, ONE JSON line on stdout

The grid is the one RTAB-Map itself serves on /map (what Nav2 plans on): a throwaway rtabmap
loads a COPY of the database (rtabmap writes to its db on close; the original is never opened)
in localization mode with no sensors, on domain 42 / localhost, and answers /rtabmap/get_map.
PNG + YAML follow nav2_map_server (trinary: 0 occupied, 254 free, 205 unknown; top row = max y).
"""
import hashlib
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time

os.environ['ROS_DOMAIN_ID'] = '42'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

import rclpy                                    # noqa: E402  (env first: read at rclpy.init)
from nav_msgs.srv import GetMap                 # noqa: E402
from PIL import Image                           # noqa: E402

LOC_YAML = os.path.expanduser('~/ros2_ws/src/rover_nav2/config/rtabmap_localization.yaml')
LOAD_TIMEOUT_S = 90


def say(code, **kw):
    print(json.dumps(kw, separators=(',', ':')))
    sys.exit(code)


def main(db, out_dir):
    name = os.path.basename(db)[:-3]
    tmp = tempfile.mkdtemp(prefix='mapget_')
    proc = None
    try:
        shutil.copy2(db, os.path.join(tmp, 'm.db'))
        proc = subprocess.Popen(
            ['/opt/ros/jazzy/lib/rtabmap_slam/rtabmap', '--ros-args', '--params-file', LOC_YAML,
             '-p', f'database_path:={tmp}/m.db', '-p', 'subscribe_depth:=false',
             '-p', 'subscribe_rgb:=false', '-p', 'subscribe_scan:=false',
             '-p', 'subscribe_odom_info:=false', '-p', 'publish_tf:=false'],
            stdout=open(os.path.join(tmp, 'rtabmap.log'), 'w'), stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL, start_new_session=True)
        rclpy.init()
        node = rclpy.create_node('rover_map_export')
        cli = node.create_client(GetMap, '/rtabmap/get_map')
        t0 = time.time()
        while not cli.wait_for_service(timeout_sec=1.0):
            if proc.poll() is not None or time.time() - t0 > LOAD_TIMEOUT_S:
                say(1, ok=False, error='rtabmap did not come up', log_tail=open(
                    os.path.join(tmp, 'rtabmap.log')).read().splitlines()[-5:])
        fut = cli.call_async(GetMap.Request())
        rclpy.spin_until_future_complete(node, fut, timeout_sec=60)
        if fut.result() is None:
            say(1, ok=False, error='get_map did not answer')
        g = fut.result().map
        w, h, res = g.info.width, g.info.height, g.info.resolution
        if w == 0 or h == 0:
            say(1, ok=False, error='map is empty (0 x 0 grid)')
        px = bytearray(w * h)
        cells = {'free': 0, 'occupied': 0, 'unknown': 0}
        for row in range(h):                    # grid row 0 = min y; image row 0 = max y
            src = g.data[row * w:(row + 1) * w]
            dst = (h - 1 - row) * w
            for col, v in enumerate(src):
                if v < 0:
                    px[dst + col] = 205; cells['unknown'] += 1
                elif v >= 65:
                    px[dst + col] = 0; cells['occupied'] += 1
                elif v <= 25:
                    px[dst + col] = 254; cells['free'] += 1
                else:
                    px[dst + col] = 205; cells['unknown'] += 1
        os.makedirs(out_dir, exist_ok=True)
        png = os.path.join(out_dir, f'{name}.png')
        yml = os.path.join(out_dir, f'{name}.yaml')
        Image.frombytes('L', (w, h), bytes(px)).save(png, optimize=False)
        q = g.info.origin.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        o = g.info.origin.position
        with open(yml, 'w') as f:
            f.write(f'image: {name}.png\nmode: trinary\nresolution: {res:.6f}\n'
                    f'origin: [{o.x:.6f}, {o.y:.6f}, {yaw:.6f}]\nnegate: 0\n'
                    f'occupied_thresh: 0.65\nfree_thresh: 0.10\n')     # 205 (unknown) is p 0.196: with 0.25 Nav2 took it for free
        sha = hashlib.sha256(open(png, 'rb').read()).hexdigest()
        say(0, ok=True, png=png, yaml=yml, sha256=sha, width=w, height=h, resolution=round(res, 6),
            origin=[round(o.x, 6), round(o.y, 6), round(yaw, 6)], frame=g.header.frame_id or 'map',
            cells=cells)
    finally:
        if proc is not None and proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=30)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
