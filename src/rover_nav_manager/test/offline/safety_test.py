#!/usr/bin/env python3
"""OFFLINE fault-injection test of rover_nav_manager: the REAL node against FakeRover and a fake Nav2 action
server that can stall, or ignore a cancel. Asserts; exit code = number of failures.

    test/offline/safety_test.py 1 & test/offline/safety_test.py 2     ~1 min; no argument = all of it, ~2 min
    (sources nothing: run it from a sourced shell; sets domain 42 / 43 itself)

1 = A before Start, B setup, C while driving · 2 = D Nav2 goals, E waiting at a stop

NOT covered: autonav_mode zeroing the wheels (needs PX4 registration) -> autonav_mode's gtest + wheels-up."""
import hashlib
import io
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time

PART = sys.argv[1] if len(sys.argv) > 1 else ''
os.environ.update(ROS_DOMAIN_ID='43' if PART == '2' else '42', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import rclpy                                                                    # noqa: E402
from PIL import Image                                                           # noqa: E402
from rover_nav_manager import revision                                          # noqa: E402
from action_msgs.msg import GoalStatus, GoalStatusArray                         # noqa: E402
from fake_px4 import FakeRover                                                  # noqa: E402
from nav_msgs.msg import OccupancyGrid                                          # noqa: E402
from nav2_msgs.action import NavigateToPose                                     # noqa: E402
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse             # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup                        # noqa: E402
from rclpy.executors import MultiThreadedExecutor                               # noqa: E402
from rclpy.parameter import Parameter                                           # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile                              # noqa: E402
from std_msgs.msg import Header, String                                                 # noqa: E402

W = tempfile.mkdtemp(prefix='nav_safety_')
SPOOL = W + '/spool'
MAPS = W + '/maps'
ZONE = [[4.0, 4.0], [6.0, 4.0], [6.0, 6.0], [4.0, 6.0]]
fails = []
DB = 'd' * 64
YAML = 'image: m.png\nresolution: 0.1\norigin: [-2.0, -2.0, 0.0]\n'


def picture():
    """10 x 10 m of floor; the lowest metre was never mapped."""
    im = Image.new('L', (100, 100), 254)
    im.paste(205, (0, 90, 100, 100))
    b = io.BytesIO()
    im.save(b, format='PNG')
    return b.getvalue()


PNG = picture()


def write_zones(zones=(ZONE,), sha=None):
    doc = {'map': 'house_map_v4', 'map_sha256': sha or hashlib.sha256(PNG).hexdigest(),
           'zones': [{'id': str(i), 'polygon': z} for i, z in enumerate(zones)]}
    with open(MAPS + '/new', 'w') as f:
        json.dump(doc, f)
    os.replace(MAPS + '/new', MAPS + '/nogo.json')


def accept(**kw):
    """What map-accept writes: the four files as they are now."""
    a = {'db_sha256': DB, 'image_sha256': revision.sha(MAPS + '/m.png'), 'yaml_sha256': revision.sha(MAPS + '/house_map_v4.yaml'),
         'zones_sha256': revision.sha(MAPS + '/nogo.json'), **kw}
    with open(MAPS + '/acc', 'w') as f:
        json.dump({'accepted_revision': a}, f)
    os.replace(MAPS + '/acc', MAPS + '/reloc.json')


class FakeCostmap:
    """The planner's costmap: 10 x 10 m around (3, 3), the zones lethal while `on`."""
    def __init__(self, node):
        self.on = self.alive = True
        self.unknown = -1                            # what the planner has where nobody has mapped
        self.node, self.pub = node, node.create_publisher(OccupancyGrid, '/global_costmap/costmap', LATCHED)
        node.create_timer(1.0, self.send)

    def send(self):
        if not self.alive:
            return
        m = OccupancyGrid()
        m.header.frame_id, m.header.stamp = 'map', self.node.get_clock().now().to_msg()
        m.info.resolution, m.info.width, m.info.height = 0.1, 100, 100
        m.info.origin.position.x = m.info.origin.position.y = -2.0
        m.data = [100 if self.on and 59 <= i <= 80 and 59 <= j <= 80 else self.unknown if j < 10 else 0 for j in range(100) for i in range(100)]
        self.pub.publish(m)


LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class FakeNav2:
    def __init__(self, node):
        self.accept_delay, self.obey_cancel, self.goals, self.succeed = 0.0, True, 0, False
        self.done = False                            # releases stuck goals
        self.srv = ActionServer(node, NavigateToPose, 'navigate_to_pose', self.execute, goal_callback=self.on_goal,
                                cancel_callback=lambda g: CancelResponse.ACCEPT if self.obey_cancel else
                                CancelResponse.REJECT, callback_group=ReentrantCallbackGroup())

    def on_goal(self, _):
        time.sleep(self.accept_delay)
        self.goals += 1
        return GoalResponse.ACCEPT

    def execute(self, g):
        while not self.done:
            if g.is_cancel_requested:
                g.canceled()
                return NavigateToPose.Result()
            if self.succeed:
                self.succeed = False
                break
            time.sleep(0.02)
        g.succeed()
        return NavigateToPose.Result()


def beat(spool, ago=0.0):
    """What nav-watch writes: G-Control has proved to have the answer that left `ago` s ago."""
    with open(spool + '/ka', 'w') as f:
        f.write(str(time.monotonic() - ago))
    os.replace(spool + '/ka', spool + '/keepalive')


def status():
    beat(SPOOL)
    return json.load(open(SPOOL + '/status.json'))


def cmd(bare=False, **c):
    """Start gets what G-Control sends with it: what the status shows now, unless the test says otherwise."""
    if c.get('cmd') == 'start' and not bare:
        s = status()
        p = s.get('plan') or s.get('job') or {}
        c = {'plan_id': p.get('plan_id') or 'none', 'stop_seq': s['stop_seq'], 'epoch': s['position']['epoch'],
             'sha256': s['position']['reference_id'] or '0' * 64, **c}
    rid = str(time.time_ns())
    tmp = f'{SPOOL}/.{rid}'
    json.dump(c, open(tmp, 'w'))
    os.replace(tmp, f'{SPOOL}/cmd/{rid}_{rid}.json')
    for _ in range(100):
        time.sleep(0.05)
        if os.path.exists(f'{SPOOL}/reply/{rid}.json'):
            return json.load(open(f'{SPOOL}/reply/{rid}.json'))
    raise TimeoutError(c)


def wait(cond, t):
    end = time.monotonic() + t
    while time.monotonic() < end:
        if cond(status()):
            return True
        time.sleep(0.1)
    return False


def check(what, ok, extra=''):
    print(('  ok    ' if ok else '  FAIL  ') + what + (f'   {extra}' if not ok else ''), flush=True)
    if not ok:
        fails.append(what)


def main():
    os.makedirs(MAPS)
    for n in ('house_map_v4', 'other'):
        open(f'{MAPS}/{n}.yaml', 'w').write(YAML)
    open(MAPS + '/m.png', 'wb').write(PNG)
    write_zones()
    accept()
    rclpy.init()
    r = FakeRover()
    r.nav, r.arm = 23, 2
    r.match = False
    nav, cm = FakeNav2(r.n), FakeCostmap(r.n)
    fp = r.n.create_publisher(GoalStatusArray, '/follow_path/_action/status', LATCHED)
    permits, revokes = [], []
    r.n.create_subscription(Header, '/nav_manager/motion_permit', lambda m:
                            permits.append(m.frame_id) if m.frame_id != 'revoke' else revokes.append(1), 10)
    ex = MultiThreadedExecutor(16)
    for n in r.nodes():
        ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    ms = rclpy.create_node('map_server')
    ms.declare_parameter('yaml_filename', MAPS + '/house_map_v4.yaml')
    ex.add_node(ms)
    mp = ms.create_publisher(OccupancyGrid, '/map', LATCHED)

    def serve_map():
        m = OccupancyGrid()
        m.header.frame_id, m.header.stamp = 'map', ms.get_clock().now().to_msg()
        mp.publish(m)
    serve_map()
    log = open(W + '/mgr.log', 'w')
    t_mgr = time.monotonic()
    mgr = subprocess.Popen(['ros2', 'run', 'rover_nav_manager', 'nav_manager', '--ros-args', '-p', 'spool:=' + SPOOL,
                            '-p', 'map_name:=house_map_v4', '-p', f'nogo_file:={MAPS}/nogo.json',
                            '-p', f'map_image:={MAPS}/m.png', '-p', f'accepted_file:={MAPS}/reloc.json',
                            '-p', 'map_db_sha256:=' + DB, '-p', 'indoor:=false'], stdout=log, stderr=log, start_new_session=True)

    def driving(t=1.0):
        a = len(permits)
        end = time.monotonic() + t
        while time.monotonic() < end:
            status()
            time.sleep(0.1)
        return len(permits) - a

    def go(x, y):
        """Move as wheels can, 2 m/s: a step at once is an odometry_reset and voids the matches."""
        x0, y0 = r.odom[:2]
        n = max(1, int(max(abs(x - x0), abs(y - y0)) / 0.1))
        for i in range(1, n + 1):
            r.odom[:2] = [x0 + (x - x0) * i / n, y0 + (y - y0) * i / n]
            time.sleep(0.06)

    def ready():
        r.match, r.info_on, r.pose_on, r.pose_corr = True, True, True, None
        return wait(lambda s: s['localised'] and s['setup_problem'] is None, 12)

    def drive():
        ok = ready()
        cmd(cmd='load', kind='goto', goal={'x': 0.7, 'y': 1.3})
        a = cmd(cmd='start')
        n = len(permits)
        return ok and a['ok'] and wait(lambda s: s['state'] == 'running' and len(permits) > n, 4) and driving() >= 7

    def stops(what, within, reason=None):
        a = time.monotonic()
        ok = wait(lambda s: s['state'] != 'running' and (reason is None or reason in (s['loc_reason'], s['reason'],
                                                                                    s['setup_problem'])), within)
        s = status()
        time.sleep(0.3)
        check(f'{what}: stops within {within} s, no permits after', ok and driving(0.6) == 0,
              f"{s['state']} {s['reason']} {s['loc_reason']} {s['setup_problem']}")
        return time.monotonic() - a
    try:
        for _ in range(100):
            if os.path.exists(SPOOL + '/status.json'):
                break
            time.sleep(0.1)
        load = dict(cmd='load', kind='goto', goal={'x': 0.7, 'y': 1.3})

        if PART in ('1', ''):
            print('A. before Start')
            wait(lambda s: s['setup_problem'] is None, 10)
            cmd(**load)
            check('pose published but no match: refused', cmd(cmd='start').get('reason') == 'not_localised')
            r.match = True
            time.sleep(0.6)
            r.match = False
            time.sleep(0.4)
            s = status()
            check('ONE match only: still refused', cmd(cmd='start').get('reason') == 'not_localised' and
                  s['loc_reason'] == 'confirming', s['loc_reason'])
            for i in range(6):                           # look-alike places: each match somewhere else
                r.match, r.pose_corr = True, [float(i % 2) * 2, 0.0]
                time.sleep(0.5)
            check('matches that disagree: refused', not status()['localised'])
            check('agreeing matches: localised', ready(), str(status()['loc_reason']))
            r.pose_corr = [0.8, 0.0]
            r.match = False
            r.corr = [0.8, 0.0]
            check('TF moved without a match: tf_mismatch', wait(lambda s: s['loc_reason'] == 'tf_mismatch', 2))
            r.corr = [0.0, 0.0]

            print('A2. position line')
            seen = {}

            def line(want, t, **kw):
                ok = wait(lambda s: s['position']['state'] == want and all(s['position'][k] == v for k, v in kw.items()), t)
                p = status()['position']
                shown = p['x'] is not None
                check(f'{want} {kw or ""}: pose {"shown" if want in ("valid", "estimated") else "hidden"}, drive_valid '
                      f'{want == "valid"}', ok and shown == (want in ('valid', 'estimated')) and
                      p['drive_valid'] == (want == 'valid') and p['map'] == 'house_map_v4', str(p))
                seen[want + ''.join(f' {v}' for v in kw.values())] = p
                return p
            ready()
            e = line('valid', 3)['epoch']
            r.match = False
            p = line('estimated', 7, reason='match_too_old')
            check('  new epoch', p['epoch'] != e)
            go(r.odom[0] + 0.5, r.odom[1])
            time.sleep(0.8)
            check('  the wheels carry it', abs((status()['position']['x'] or 99) - p['x'] - 0.5) < 0.05, str(status()['position']))
            line('invalid', 20)
            go(r.odom[0] - 0.5, r.odom[1])
            check('  back after new matches', ready() and wait(lambda s: s['position']['drive_valid'], 5))
            r.rt.set_parameters([Parameter('database_path', value='/maps/other.db')])
            line('invalid', 4, reason='wrong_map')
            r.rt.set_parameters([Parameter('database_path', value='/maps/house_map_v4.db')])
            check('  right map again', wait(lambda s: s['position']['drive_valid'], 6), str(status()['position']))
            ready()
            r.match = False
            line('estimated', 7, reason='match_too_old')
            r.rt.set_parameters([Parameter('database_path', value='/maps/other.db')])
            line('invalid', 3, reason='wrong_map')
            r.rt.set_parameters([Parameter('database_path', value='/maps/house_map_v4.db')])
            time.sleep(2)
            ready()
            r.match = False
            line('estimated', 7, reason='match_too_old')
            r.odom_on = False
            t = time.monotonic()
            line('invalid', 2)
            check('  wheels silent: estimate hidden within 2 s', time.monotonic() - t < 3)
            r.odom_on = True
            ready()
            line('valid', 5)
            open(MAPS + '/m2.png', 'wb').write(b'other image')
            os.rename(MAPS + '/m.png', MAPS + '/keep')
            os.replace(MAPS + '/m2.png', MAPS + '/m.png')
            check('another image under the same name: no pose, not drivable', wait(
                lambda s: not s['position']['drive_valid'] and s['position']['x'] is None, 3), str(status()['position']))
            os.replace(MAPS + '/keep', MAPS + '/m.png')
            serve_map()
            time.sleep(1.5)
            ready()
            line('valid', 6)
            os.rename(MAPS + '/m.png', MAPS + '/gone')
            line('invalid', 3, reason='nothing_selected')
            os.rename(MAPS + '/gone', MAPS + '/m.png')
            serve_map()
            if os.environ.get('SAMPLES'):                # keep the real lines, e.g. for the G-Control side
                json.dump(seen, open(os.environ['SAMPLES'], 'w'), indent=1)

            print('A3. display only')
            sp = W + '/spool_display'
            d = subprocess.Popen(['ros2', 'run', 'rover_nav_manager', 'nav_manager', '--ros-args', '-r', '__node:=display',
                                  '-p', 'spool:=' + sp, '-p', 'map_name:=house_map_v4', '-p', f'nogo_file:={MAPS}/nogo.json',
                                  '-p', f'map_image:={MAPS}/m.png', '-p', 'display_only:=true', '-p', 'indoor:=false'], stdout=log, stderr=log,
                                 start_new_session=True)
            ready()
            ok = False
            for _ in range(100):
                time.sleep(0.1)
                try:
                    ds = json.load(open(sp + '/status.json'))
                    ok = ds['position']['drive_valid'] and ds['setup_problem'] == 'display_only'
                except (OSError, ValueError):
                    pass
                if ok:
                    break
            check('everything else right: shows the position, setup_problem display_only', ok)
            n = len(permits)
            rep = []
            p = ds['position']
            beat(sp)
            for i, c in enumerate(({**load, 'plan_id': 'p'}, dict(cmd='start', plan_id='p', stop_seq=ds['stop_seq'], epoch=p['epoch'],
                                                                  sha256=p['reference_id']))):
                json.dump(c, open(f'{sp}/.c{i}', 'w'))
                os.replace(f'{sp}/.c{i}', f'{sp}/cmd/{i}_{i}.json')
                for _ in range(40):
                    time.sleep(0.05)
                    if os.path.exists(f'{sp}/reply/{i}.json'):
                        rep.append(json.load(open(f'{sp}/reply/{i}.json')))
                        break
            time.sleep(1)
            check('  armed in AutoNav, plan loaded: Start refused, no permit', len(rep) == 2 and rep[1].get('reason') ==
                  'display_only' and len(permits) == n, str(rep))
            os.killpg(d.pid, signal.SIGINT)
            d.wait(10)

            print('B. setup')
            ready()
            ms.set_parameters([Parameter('yaml_filename', value=MAPS + '/other.yaml')])
            check('Nav2 has another map: refused', wait(lambda s: s['setup_problem'] == 'wrong_map', 5) and
                  cmd(cmd='start').get('reason') == 'wrong_map')
            ms.set_parameters([Parameter('yaml_filename', value=MAPS + '/house_map_v4.yaml')])
            r.rt.set_parameters([Parameter('database_path', value='/maps/other.db')])
            check('RTAB-Map has another map: refused', wait(lambda s: s['setup_problem'] == 'wrong_map', 5))
            r.rt.set_parameters([Parameter('database_path', value='/maps/house_map_v4.db')])
            r.autonav.set_parameters([Parameter('motion_permit.required', value=False)])
            check('motion permit not enforced: refused', wait(lambda s: s['setup_problem'] == 'motion_permit_not_enforced', 5)
                  and cmd(cmd='start').get('reason') == 'motion_permit_not_enforced')
            r.autonav.set_parameters([Parameter('motion_permit.required', value=True),
                                      Parameter('motion_permit.max_speed', value=0.20)])
            time.sleep(2.5)
            check('permit speed cap above our limit: refused', status()['setup_problem'] == 'motion_permit_not_enforced')
            r.autonav.set_parameters([Parameter('motion_permit.max_speed', value=0.15),
                                      Parameter('position_wait.enabled', value=False)])
            check('position wait off: refused', wait(lambda s: s['setup_problem'] == 'position_wait_not_enabled', 5))
            r.autonav.set_parameters([Parameter('position_wait.enabled', value=True), Parameter('disarm_guard.enabled', value=False)])
            check('disarm guard off: refused', wait(lambda s: s['setup_problem'] == 'disarm_guard_not_enabled', 5))
            r.autonav.set_parameters([Parameter('disarm_guard.enabled', value=True)])

            print('B2. no-go zones')
            ready()
            check('goal in a zone: refused', cmd(cmd='load', kind='goto', goal={'x': 5, 'y': 5})['reason'] ==
                  'goal_in_nogo_zone')
            check('goal 0.3 m beside a zone: refused', cmd(cmd='load', kind='goto', goal={'x': 3.7, 'y': 5}).get('reason') ==
                  'goal_in_nogo_zone')
            check('mission with one step in a zone: refused', cmd(cmd='load', kind='mission', steps=[
                {'x': 0, 'y': 0}, {'x': 5, 'y': 5}]).get('reason') == 'goal_in_nogo_zone')
            os.rename(MAPS + '/nogo.json', MAPS + '/away')
            check('no zone file: refused', wait(lambda s: s['setup_problem'] == 'nogo_missing', 3))
            open(MAPS + '/nogo.json', 'w').write('{"zones": [')
            check('broken zone file: refused', wait(lambda s: s['setup_problem'] == 'nogo_invalid', 3))
            write_zones(sha='0')
            check('zones of another map image: refused', wait(lambda s: s['setup_problem'] == 'nogo_wrong_map', 3))
            write_zones()
            check('right zones again: accepted', wait(lambda s: s['setup_problem'] is None, 4))
            cm.on = False
            check('zones not in the planner costmap: refused', wait(lambda s: s['setup_problem'] == 'nogo_not_active', 3))
            cm.on = True
            cm.unknown = 0
            check('never-mapped space free for the planner: refused', wait(lambda s: s['setup_problem'] == 'unknown_space_open', 3))
            cm.unknown = -1
            check('drives with the zones active', drive(), str(status()))
            cm.unknown = 0
            stops('never-mapped space opens while driving', 3.0, 'unknown_space_open')
            cm.unknown = -1
            cm.alive = False
            stops('planner costmap goes silent', 7.5, 'nogo_not_active')
            cm.alive = True
            check('drives', drive(), str(status()))
            go(3.4, 5.0)                                 # 0.25 m before the zone with the nose, all else healthy
            check('  near a zone, body clear: still drives', driving() >= 7 and status()['setup_problem'] is None,
                  str(status()['setup_problem']))
            go(3.7, 5.0)                                 # nose at 4.045: 4.5 cm inside
            stops('body touches a zone', 1.0, 'in_nogo_zone')
            check('  Start refused there', cmd(cmd='start').get('reason') == 'in_nogo_zone')
            go(-0.34, -0.56)
            time.sleep(1)
            os.replace(shutil.copy(MAPS + '/m.png', MAPS + '/m2.png'), MAPS + '/m.png')     # same bytes, new file
            check('map image replaced after Nav2 loaded it: refused', wait(lambda s: s['setup_problem'] == 'nogo_wrong_map', 3))
            serve_map()
            check('  Nav2 reloads it: accepted', wait(lambda s: s['setup_problem'] is None, 4))

            print('B3. exactly what was accepted')
            os.rename(MAPS + '/reloc.json', MAPS + '/away')
            check('never accepted: refused', wait(lambda s: s['setup_problem'] == 'map_not_accepted', 3) and
                  cmd(cmd='start').get('reason') in ('map_not_accepted', 'map_changed'))
            os.rename(MAPS + '/away', MAPS + '/reloc.json')
            check('  accepted: ready', wait(lambda s: s['setup_problem'] is None, 3), str(status()['setup_problem']))
            accept(db_sha256='e' * 64)
            check('RTAB-Map runs on another map file, same name: refused', wait(
                lambda s: s['setup_problem'] == 'map_changed_since_accept', 3))
            accept()
            write_zones((ZONE, [[4.5, 4.5], [5.0, 4.5], [5.0, 5.0]]))
            check('zones edited after the yes: refused', wait(lambda s: s['setup_problem'] == 'zones_changed_since_accept', 4),
                  str(status()['setup_problem']))
            write_zones()
            open(MAPS + '/house_map_v4.yaml', 'a').write('origin: [9, 9, 0]\n')
            time.sleep(0.1)
            serve_map()
            check('other scale or origin, same picture: refused', wait(lambda s: s['setup_problem'] == 'map_changed_since_accept', 4),
                  str(status()['setup_problem']))
            open(MAPS + '/house_map_v4.yaml', 'w').write(YAML)
            time.sleep(0.1)
            serve_map()
            check('  all as accepted: drives', drive(), str(status()))
            accept(zones_sha256='e' * 64)
            stops('the yes is for something else now', 1.5, 'zones_changed_since_accept')
            accept()
            check('  drives again', drive(), str(status()))
            cmd(cmd='stop')

            print('C. while driving')
            check('drives when everything is right', drive(), str(status()))
            if fails:
                raise SystemExit('basics fail, the rest would prove nothing')
            r.corr = [1.0, 0.0]
            stops('position jumps 1 m (match + TF together)', 1.2)
            check('  jump over, matches agree again: holds, no motion', wait(lambda s: s['localised'], 5) and
                  driving() == 0)
            r.corr = [0.0, 0.0]
            time.sleep(0.8)                              # let that jump be seen first
            check('drives again only after Start', drive())
            r.match = False
            t = stops('no more matches', 6.2, 'match_too_old')
            check('  and not before 4 s', t > 4.0, f'{t:.1f}')
            check('drives', drive())
            r.info_on = False
            stops('/info silent', 3.2, 'rtabmap_silent')
            check('drives', drive())
            r.pose_on = False
            stops('/localization_pose silent', 3.2, 'rtabmap_silent')
            check('drives', drive())
            r.ref = 0
            stops('RTAB-Map restarts (ref_id back), first frame matches', 1.2)
            check('drives', drive())
            ms.set_parameters([Parameter('yaml_filename', value=MAPS + '/other.yaml')])
            stops('map swapped under Nav2', 3.0, 'wrong_map')
            ms.set_parameters([Parameter('yaml_filename', value=MAPS + '/house_map_v4.yaml')])

            check('drives', drive())
            r.autonav.destroy_node()                     # crashed: nobody answers any more
            stops('autonav_mode gone: its old answer expires', 5.0, 'autonav_not_verified')
            r.new_autonav(required=False)
            ex.add_node(r.autonav)
            check('  back WITHOUT the permit: refused', wait(lambda s: s['setup_problem'] == 'motion_permit_not_enforced', 4))
            r.autonav.destroy_node()
            r.new_autonav()
            ex.add_node(r.autonav)

            check('drives', drive())
            old = (r.rt, r.pi, r.pp)
            r.new_rtabmap('house_map_v4')                # a second localiser; ids and stamps carry straight on
            ex.add_node(r.rt)
            stops('second RTAB-Map appears (ids continue)', 1.5)
            check('  two localisers: never localised', not wait(lambda s: s['localised'], 4) and
                  status()['loc_reason'] == 'two_localisers')
            old[0].destroy_publisher(old[1])
            old[0].destroy_publisher(old[2])
            time.sleep(0.8)
            check('another RTAB-Map than the one verified: refused', wait(lambda s: s['localised'], 12) and
                  wait(lambda s: s['setup_problem'] == 'map_not_verified', 4) and not drive(), str(status()['setup_problem']))

        if PART in ('2', ''):
            print('D. Nav2 goals')
            time.sleep(0.5)
            beat(SPOOL, ago=time.monotonic() - t_mgr + 0.05)
            time.sleep(0.3)
            a = json.load(open(SPOOL + '/status.json'))
            a = cmd(bare=True, cmd='start', plan_id='x', stop_seq=a['stop_seq'], epoch=a['position']['epoch'], sha256='0' * 64)
            check('a proof from before the manager started is not used', a['ok'] is False and nav.goals == 0, str(a)[:200])
            ready()
            cmd(**load)
            p = status()['position']
            e, sha = p['epoch'], p['reference_id']
            check('Start for an older position: refused, nothing moves', cmd(cmd='start', epoch=e - 1, sha256=sha).get('reason')
                  == 'position_changed' and driving(0.6) == 0 and status()['state'] != 'running')
            check('Start for another map image: refused', cmd(cmd='start', epoch=e, sha256='0' * 64).get('reason') == 'map_changed')
            for k in ('plan_id', 'stop_seq', 'epoch', 'sha256'):
                check(f'Start without {k}: refused', cmd(cmd='start', **{k: None}).get('reason') == 'guard_missing')
            check('Start with nothing: refused, nothing moves', cmd(bare=True, cmd='start').get('reason') == 'guard_missing' and
                  driving(0.6) == 0 and status()['state'] != 'running')
            s = status()
            time.sleep(5.5)                              # nobody proves the link
            p = json.load(open(SPOOL + '/status.json'))
            a = cmd(bare=True, cmd='start', plan_id=s['plan']['plan_id'], stop_seq=s['stop_seq'], epoch=p['position']['epoch'],
                    sha256=sha)
            check('Start with all four but no proven link: refused', a.get('reason') == 'no_link', str(a)[:200])
            beat(SPOOL, ago=6.0)                         # noticed now, but proved long ago: a frozen manager wakes up
            time.sleep(0.3)
            check('an old proof, seen only now: refused', cmd(bare=True, cmd='start', plan_id=s['plan']['plan_id'], stop_seq=s['stop_seq'],
                                                              epoch=p['position']['epoch'], sha256=sha).get('reason') == 'no_link')
            check('the same plan_id for another goal: refused', cmd(**{**load, 'plan_id': s['plan']['plan_id']}).get('reason') == 'plan_id_used')
            check('  malformed: refused', cmd(cmd='start', epoch='x').get('error') == 'rejected')
            r.pose_corr = [3.0, 0.0]                     # the position jumps after the operator looked
            wait(lambda s: s['position']['epoch'] != e, 6)
            check('  the position jumped since: refused', cmd(cmd='start', epoch=e, sha256=sha).get('reason') == 'position_changed'
                  and driving(0.6) == 0)
            ready()
            wait(lambda s: s['position']['drive_valid'], 12)
            p = status()['position']
            check('Start for the position now: drives', cmd(cmd='start', epoch=p['epoch'], sha256=p['reference_id'])['ok'] and
                  wait(lambda s: s['state'] == 'running', 3) and driving() >= 5)
            cmd(cmd='cancel')
            time.sleep(2.0)
            nav.accept_delay = 1.5
            cmd(**load)
            cmd(cmd='start')
            check('goal not accepted yet: running but NO permit', driving(1.0) == 0 and status()['state'] == 'running')
            check('  accepted: permits flow', wait(lambda s: s['state'] == 'running', 1) and driving(1.5) >= 5)
            n, old = len(revokes), permits[-1]
            cmd(cmd='stop')
            nav.accept_delay = 0.0
            cmd(cmd='start')
            check('Stop then Start at once: revoked, nothing while the old speed fades out (1.6 s)', len(revokes) > n and
                  driving(1.6) == 0)
            check('  then drives, with a new permit id', wait(lambda s: permits[-1] != old, 1) and driving() >= 7)
            nav.obey_cancel = False
            cmd(cmd='stop')
            time.sleep(0.3)
            check('Nav2 ignores the cancel: no permit all the same', driving() == 0)
            a = cmd(cmd='start')
            check('Start while the old goal still lives: no permit', a['ok'] and driving(1.5) == 0)
            check('  and the leg fails instead of driving', wait(lambda s: 'goal_not_settled' in str(s['reason']), 3),
                  str(status()['reason']))
            nav.obey_cancel, nav.done = True, True
            time.sleep(0.5)
            nav.done = False
            check('old goals gone: drives again', drive(), str(status()))

            other = ActionClient(r.n, NavigateToPose, 'navigate_to_pose')
            f = other.send_goal_async(NavigateToPose.Goal())
            time.sleep(0.3)
            check('another client gives Nav2 a goal: permit withdrawn', driving() == 0)
            check('  and the leg ends', wait(lambda s: 'goal_not_settled' in str(s['reason']), 3), str(status()['reason']))
            f.result().cancel_goal_async()
            time.sleep(0.3)
            nav.accept_delay = 3.4
            cmd(**load)
            cmd(cmd='start')
            n = len(permits)
            driving(4.0)
            check('goal accepted after the 3 s limit: never drives', len(permits) == n and status()['state'] != 'running')
            nav.accept_delay = 0.0
            check('drives', drive(), str(status()))
            m = GoalStatusArray(status_list=[GoalStatus(status=GoalStatus.STATUS_EXECUTING)])
            m.status_list[0].goal_info.stamp.sec = 1     # a path accepted before our goal, reported only now
            fp.publish(m)
            time.sleep(0.4)
            check('an older FollowPath still drives: permit withdrawn', driving() == 0)
            fp.publish(GoalStatusArray())
            s = status()                                 # the leg ends by itself 3.0 s after the disturbance
            check('  it ended: still nothing while its speed fades out (1.6 s)', driving(1.6) == 0)
            check('  the leg ends', wait(lambda s: 'goal_not_settled' in str(s['reason']), 3), str(status()['reason']))
            a = cmd(cmd='start', stop_seq=s['stop_seq'])
            check('  a Start from before that end: refused', a.get('reason') == 'stale_start', str(a)[:300])
            check('  then drives again', drive(), str(status()))
            nav.srv.destroy()
            stops('Nav2 disappears', 3.0)
            nav = FakeNav2(r.n)                          # a new instance: the old goals went with the old one
            time.sleep(1.5)
            check('new Nav2: drives again', drive(), str(status()))

            print('E. waiting at a stop')
            cmd(cmd='cancel')
            ready()
            cmd(cmd='load', kind='mission', steps=[{'x': 0.7, 'y': 1.3, 'wait_s': 60}, {'x': 0, 'y': 0}])
            cmd(cmd='start')
            driving(0.5)
            nav.succeed = True
            check('goal reached: waits, no permit', wait(lambda s: s['state'] == 'waiting', 2) and driving() == 0)
            g = nav.goals
            r.info_on = False
            wait(lambda s: s['state'] == 'waiting_position', 4)
            ready()
            wait(lambda s: s['state'] == 'waiting_start', 3)
            a = cmd(cmd='start')
            check('position lost and back during the wait, Start: waits again, no new goal, no permit',
                  a['ok'] and status()['state'] == 'waiting' and driving() == 0 and nav.goals == g, str(a)[:200])
        if PART != '1':
            print('F. position bridge: only after "on the floor", for this goal')
            cmd(cmd='cancel')
            r.gps = False
            ready()
            cmd(cmd='load', kind='goto', goal={'x': 0.7, 'y': 1.3})
            check('indoors, no bridge at all: Start is refused', wait(lambda s: s['state'] == 'waiting_start', 5) and cmd(cmd='start').get('reason') == 'bridge_not_running', str(status()))
            req, br = [], {'id': '', 'sending': False, 'reason': 'not_asked'}
            r.n.create_subscription(Header, '/nav_manager/bridge_request', lambda m: req.append(m.frame_id), 10)
            bp = r.n.create_publisher(String, '/rover_ekf_bridge/state', 1)

            unused = []

            def bridge():                                # what gate.hpp does
                what, i = req[-1].split(':') if req else ('off', '')
                i = br['id'] if r.arm == 2 and br['sending'] else i
                on = br['sending'] if r.arm == 2 and what != 'fault' else what == 'on' and r.arm == 1
                br.update(id=i if on else '', sending=on, reason='' if on else 'not_asked')
                r.fused = on and not unused
                bp.publish(String(data=json.dumps(br)))
            r.n.create_timer(0.2, bridge)
            time.sleep(1)
            word = cmd(cmd='start').get('reason')
            line = lambda st, t=4: wait(lambda s: (s['bridge'] or {}).get('state') == st, t)          # noqa: E731
            cmd(cmd='cancel')
            r.arm = 1
            ready()
            a = cmd(cmd='load', kind='goto', goal={'x': 0.7, 'y': 1.3})
            pid = a['plan_id']
            check('armed in AutoNav without the word: Start is refused', word == 'floor_not_confirmed', str(word))
            check('a loaded goal alone asks for nothing', wait(lambda s: s['bridge']['needs_floor'] and req, 5) and req[-1].startswith('off:'), str(status()['bridge']))
            check('floor without the yes is refused', cmd(cmd='floor', plan_id=pid).get('reason') == 'on_floor_missing')
            check('floor for another goal is refused', cmd(cmd='floor', plan_id='x', on_floor=True).get('reason') == 'plan_changed')
            r.arm = 2
            time.sleep(0.5)
            check('floor while armed is refused', cmd(cmd='floor', plan_id=pid, on_floor=True).get('reason') == 'disarm_first')
            r.nav = 0
            time.sleep(0.5)
            check('  also armed in Manual', cmd(cmd='floor', plan_id=pid, on_floor=True).get('reason') == 'disarm_first')
            r.arm, r.nav, r.gps = 1, 23, True
            time.sleep(0.5)
            check('floor with GPS in use is refused', cmd(cmd='floor', plan_id=pid, on_floor=True).get('reason') == 'gps_active')
            r.gps = False
            time.sleep(0.5)
            check('floor for this goal: ready to arm', cmd(cmd='floor', plan_id=pid, on_floor=True)['ok'] and line('ready_to_arm'), str(status()['bridge']))
            r.arm = 2
            check('armed: in use', line('in_use'), str(status()['bridge']))
            unused.append(1)
            check('PX4 does not use the wheel speed: Start is refused', line('getting_ready') and cmd(cmd='start').get('reason') == 'wheel_speed_not_used', str(status()['bridge']))
            unused.clear()
            line('in_use')
            check('Start drives', wait(lambda s: s['state'] == 'waiting_start', 3) and cmd(cmd='start')['ok'] and wait(lambda s: s['state'] == 'running', 3))
            # Wheels in the air: they turn, the map says it stands.
            for _ in range(60):
                r.odom[0] += 0.03
                r.corr[0] -= 0.03
                time.sleep(0.1)
                if req[-1].startswith('fault:'):
                    break
            check('wheels turn, the map stands still: fault', any(q.startswith('fault:') for q in req), str(req[-3:]))
            r.arm = 1
            check('  then off, and it asks again', wait(lambda s: s['bridge']['reason'] == 'wheels_slip' and s['bridge']['needs_floor'], 8), str(status()['bridge']))
            check('  and the reason is kept to be seen', (status().get('last_fault') or {}).get('reason') == 'wheels_slip', str(status().get('last_fault')))
            sp = r.n.create_publisher(String, '/autonav_mode/safety_stop', 10)
            time.sleep(1)
            for _ in range(3):
                sp.publish(String(data='{"id":"1","reason":"overspeed","speed":0.33}'))
                time.sleep(0.1)
            check('a safety stop of autonav_mode is shown', wait(lambda s: (s.get('last_fault') or {}).get('reason') == 'overspeed' and s['last_fault']['speed'] == 0.33, 3), str(status().get('last_fault')))
            cmd(cmd='cancel')
        check('manager log has no errors', 'manager error' not in open(W + '/mgr.log').read())
    except SystemExit as e:
        print(e)
    finally:
        nav.done = True
        os.killpg(mgr.pid, signal.SIGINT)
        try:
            mgr.wait(5)
        except subprocess.TimeoutExpired:
            os.killpg(mgr.pid, signal.SIGKILL)
    print(f'{len(fails)} FAILED {fails}  (manager log {W}/mgr.log)' if fails else 'ALL PASSED')
    if not fails:
        shutil.rmtree(W)
    sys.stdout.flush()
    os._exit(len(fails))


if __name__ == '__main__':
    main()
