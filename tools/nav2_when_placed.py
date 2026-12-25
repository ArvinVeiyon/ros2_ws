#!/usr/bin/env python3
"""Nav2 for driving on an accepted map; started by loc_job.py beside RTAB-Map and the manager (never by hand).

    nav2_when_placed.py <map> <sha256 of its PNG> <map yaml> <status.json of the manager>

Waits until the position on THIS map is valid (Nav2's costmaps give up after 60 s without it), then runs nav2_map_nav.launch.py.
Ends when Nav2 does not come up, when one of its servers dies, or when its watchdog reports one: loc_job then counts the job as dead and
loc_auto starts it again. The rover does not move from any of this: that takes the operator's Start in G-Control."""
import json
import os
import signal
import subprocess
import sys
import threading
import time

UP_S = 120.0
BAD = ('CRITICAL FAILURE', 'Failed to bring up all requested nodes', 'process has died')


def placed(path, name, sha, now=None):
    try:
        if not -0.5 <= (now or time.time()) - os.stat(path).st_mtime < 2:
            return False
        p = json.load(open(path)).get('position') or {}
    except (OSError, ValueError, AttributeError):
        return False
    return p.get('state') == 'valid' and p.get('map') == name and p.get('reference_id') == sha


def main(name, sha, yaml, status):
    stopping = []
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stopping.append(1))
    while not placed(status, name, sha):
        if stopping:
            return 0
        time.sleep(0.5)
    print('position valid: starting Nav2', flush=True)
    cmd = os.environ.get('NAV2_CMD', 'ros2 launch rover_nav2 nav2_map_nav.launch.py').split()
    p = subprocess.Popen([*cmd, f'map:={yaml}'], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    seen = {}

    def listen():
        for line in p.stdout:
            print(line, end='', flush=True)
            if 'Managed nodes are active' in line:
                seen['up'] = True
            if any(b in line for b in BAD) and not stopping:
                seen.setdefault('bad', line.strip())

    t = threading.Thread(target=listen, daemon=True)
    t.start()
    end = time.monotonic() + UP_S
    why = None
    while p.poll() is None and not stopping and not why:
        time.sleep(0.2)
        why = seen.get('bad') or (None if 'up' in seen or time.monotonic() < end else f'not active after {UP_S:.0f} s')
    if p.poll() is None:
        p.send_signal(signal.SIGINT)                     # loc_job's own signal reaches the whole group anyway
        try:
            p.wait(10)
        except subprocess.TimeoutExpired:
            pass                                         # loc_job kills what is left of the group
    t.join(1)
    if stopping:
        return 0
    print(f'Nav2 ended: {why or "exit " + str(p.poll())}', flush=True)
    return 1


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:]))
