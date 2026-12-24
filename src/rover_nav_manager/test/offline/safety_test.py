#!/usr/bin/env python3
"""OFFLINE fault-injection test of rover_nav_manager: the REAL node against FakeRover and a fake Nav2 action
server that can stall, or ignore a cancel. Asserts; exit code = number of failures.

    test/offline/safety_test.py 1 & test/offline/safety_test.py 2     ~1 min; no argument = all of it, ~2 min
    (sources nothing: run it from a sourced shell; sets domain 42 / 43 itself)

1 = A before Start, B setup, C while driving · 2 = D Nav2 goals, E waiting at a stop

NOT covered: autonav_mode zeroing the wheels (needs PX4 registration) -> autonav_mode's gtest + wheels-up."""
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
from action_msgs.msg import GoalStatus, GoalStatusArray                         # noqa: E402
from fake_px4 import FakeRover                                                  # noqa: E402
from nav2_msgs.action import NavigateToPose                                     # noqa: E402
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse             # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup                        # noqa: E402
from rclpy.executors import MultiThreadedExecutor                               # noqa: E402
from rclpy.parameter import Parameter                                           # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile                              # noqa: E402
from std_msgs.msg import Header                                                 # noqa: E402

W = tempfile.mkdtemp(prefix='nav_safety_')
SPOOL = W + '/spool'
fails = []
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


def status():
    open(SPOOL + '/keepalive', 'a').close()
    os.utime(SPOOL + '/keepalive')
    return json.load(open(SPOOL + '/status.json'))


def cmd(**c):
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
    rclpy.init()
    r = FakeRover()
    r.nav, r.arm = 23, 2
    r.match = False
    nav = FakeNav2(r.n)
    fp = r.n.create_publisher(GoalStatusArray, '/follow_path/_action/status', LATCHED)
    permits, revokes = [], []
    r.n.create_subscription(Header, '/nav_manager/motion_permit', lambda m:
                            permits.append(m.frame_id) if m.frame_id != 'revoke' else revokes.append(1), 10)
    ex = MultiThreadedExecutor(16)
    for n in r.nodes():
        ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    ms = rclpy.create_node('map_server')
    ms.declare_parameter('yaml_filename', '/maps/house_map_v4.yaml')
    ex.add_node(ms)
    log = open(W + '/mgr.log', 'w')
    mgr = subprocess.Popen(['ros2', 'run', 'rover_nav_manager', 'nav_manager', '--ros-args', '-p', 'spool:=' + SPOOL,
                            '-p', 'map_name:=house_map_v4'], stdout=log, stderr=log, start_new_session=True)

    def driving(t=1.0):
        a = len(permits)
        end = time.monotonic() + t
        while time.monotonic() < end:
            status()
            time.sleep(0.1)
        return len(permits) - a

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

            print('B. setup')
            ready()
            ms.set_parameters([Parameter('yaml_filename', value='/maps/other.yaml')])
            check('Nav2 has another map: refused', wait(lambda s: s['setup_problem'] == 'wrong_map', 5) and
                  cmd(cmd='start').get('reason') == 'wrong_map')
            ms.set_parameters([Parameter('yaml_filename', value='/maps/house_map_v4.yaml')])
            r.rt.set_parameters([Parameter('database_path', value='/maps/other.db')])
            check('RTAB-Map has another map: refused', wait(lambda s: s['setup_problem'] == 'wrong_map', 5))
            r.rt.set_parameters([Parameter('database_path', value='/maps/house_map_v4.db')])
            r.autonav.set_parameters([Parameter('motion_permit.required', value=False)])
            check('motion permit not enforced: refused', wait(lambda s: s['setup_problem'] == 'motion_permit_not_enforced', 5)
                  and cmd(cmd='start').get('reason') == 'motion_permit_not_enforced')
            r.autonav.set_parameters([Parameter('motion_permit.required', value=True),
                                      Parameter('motion_permit.max_speed', value=0.35)])
            time.sleep(2.5)
            check('permit speed cap above our limit: refused', status()['setup_problem'] == 'motion_permit_not_enforced')
            r.autonav.set_parameters([Parameter('motion_permit.max_speed', value=0.30),
                                      Parameter('position_wait.enabled', value=False)])
            check('position wait off: refused', wait(lambda s: s['setup_problem'] == 'position_wait_not_enabled', 5))
            r.autonav.set_parameters([Parameter('position_wait.enabled', value=True)])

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
            old = (r.rt, r.pi, r.pp)
            r.new_rtabmap('house_map_v4')                # a second localiser; ids and stamps carry straight on
            ex.add_node(r.rt)
            stops('second RTAB-Map appears (ids continue)', 1.5)
            check('  two localisers: never localised', not wait(lambda s: s['localised'], 4) and
                  status()['loc_reason'] == 'two_localisers')
            old[0].destroy_publisher(old[1])
            old[0].destroy_publisher(old[2])
            time.sleep(0.8)
            check('drives with the new one', drive(), str(status()))
            r.ref = 0
            stops('RTAB-Map restarts (ref_id back), first frame matches', 1.2)
            check('drives', drive())
            ms.set_parameters([Parameter('yaml_filename', value='/maps/other.yaml')])
            stops('map swapped under Nav2', 3.0, 'wrong_map')
            ms.set_parameters([Parameter('yaml_filename', value='/maps/house_map_v4.yaml')])

            check('drives', drive())
            r.autonav.destroy_node()                     # crashed: nobody answers any more
            stops('autonav_mode gone: its old answer expires', 5.0, 'autonav_not_verified')
            r.new_autonav(required=False)
            ex.add_node(r.autonav)
            check('  back WITHOUT the permit: refused', wait(lambda s: s['setup_problem'] == 'motion_permit_not_enforced', 4))
            r.autonav.destroy_node()
            r.new_autonav()
            ex.add_node(r.autonav)

        if PART in ('2', ''):
            print('D. Nav2 goals')
            ready()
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
            check('  it ended: still nothing while its speed fades out (1.6 s)', driving(1.6) == 0)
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
