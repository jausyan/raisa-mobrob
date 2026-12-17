#!/usr/bin/env python3
"""Local end-to-end test of the help mission, no robot, no camera: fake Reeman bridge (python), the REAL vision_face (synthetic frames),
the REAL mission_server and the REAL raisa_web panel on a private ROS domain. The "raised hand" is a fake vision_face/hand message
(the classifier itself is tested in test_vision_modes.py). Run: script/test_help_e2e.sh"""
import json
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Empty, String

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PORT = int(os.environ.get('TEST_PORT', '8392'))
BASE = 'http://127.0.0.1:%d' % PORT
fails = []


def check(name, ok, info=''):
    print(('  ok   ' if ok else '  FAIL ') + name + ('  [%s]' % info if info and not ok else ''))
    if not ok:
        fails.append(name)


class World(Node):
    """fake reeman_bridge + the camera of vision_face + the classifier output"""
    def __init__(self):
        super().__init__('fake_world')
        self.pose_pub = self.create_publisher(PoseStamped, 'reeman/pose', 10)
        self.nav_pub = self.create_publisher(String, 'reeman/nav_status', 10)
        self.gst_pub = self.create_publisher(String, 'reeman/goal_status', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, 'reeman/map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.img_pub = self.create_publisher(Image, 'smoke/image', qos_profile_sensor_data)
        self.hand_pub = self.create_publisher(String, 'vision_face/hand', 10)
        self.goals, self.vf_state, self.mode = [], '', ''
        self.x = self.y = 0.0
        self.goal = None
        self.t_goal = 0.0
        self.unpaused_goals = 0
        self.create_subscription(PoseStamped, 'goal_pose', self.on_goal, 10)
        self.create_subscription(Empty, 'cancel', lambda m: setattr(self, 'goal', None), 10)
        self.create_subscription(String, 'vision_face/state', lambda m: setattr(self, 'vf_state', m.data), 10)
        self.create_subscription(String, 'vision_face/mode', lambda m: setattr(self, 'mode', m.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        g = OccupancyGrid()
        g.info.resolution, g.info.width, g.info.height = 0.1, 40, 30
        g.info.origin.orientation.w = 1.0
        g.data = [0] * (40 * 30)
        g.header.frame_id = 'map'
        self.map_pub.publish(g)
        self.create_timer(0.1, self.tick)

    def on_goal(self, m):
        self.goals.append((m.pose.position.x, m.pose.position.y))
        if self.vf_state not in ('PAUSED',):
            self.unpaused_goals += 1
        self.goal = (m.pose.position.x, m.pose.position.y)
        self.t_goal = time.time()
        self.gst_pub.publish(String(data='sent'))

    def tick(self):
        p = PoseStamped()
        p.header.stamp = self.get_clock().now().to_msg()
        p.header.frame_id = 'map'
        p.pose.position.x, p.pose.position.y, p.pose.orientation.w = self.x, self.y, 1.0
        self.pose_pub.publish(p)
        if self.goal and time.time() - self.t_goal < 1.0:
            self.nav_pub.publish(String(data='{"res":1,"reason":0,"dist":2.0}'))
        elif self.goal:
            self.x, self.y = self.goal
            self.nav_pub.publish(String(data='{"res":3,"reason":0,"dist":0.0}'))
        else:
            self.nav_pub.publish(String(data='{"res":6,"reason":0,"dist":0.0}'))
        m = Image()
        m.header.stamp = self.get_clock().now().to_msg()
        m.height, m.width, m.encoding, m.step = 180, 320, 'bgr8', 960
        m.data = np.full((180, 320, 3), 90, np.uint8).tobytes()
        self.img_pub.publish(m)

    def raise_hand(self, seconds=1.5, hz=10):
        end = time.time() + seconds
        while time.time() < end:
            self.hand_pub.publish(String(data=json.dumps({'stamp': time.time(), 'present': True, 'label': 'Kertas', 'confidence': 0.96})))
            time.sleep(1.0 / hz)


def http(method, path, body=None):
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(BASE + path, data=data, method=method, headers={'Content-Type': 'application/json', 'X-Raisa-Web': '1'})
    try:
        with urllib.request.urlopen(req, timeout=4) as r:
            return r.status, json.loads(r.read() or b'{}')
    except urllib.error.HTTPError as e:
        try:
            return e.code, json.loads(e.read() or b'{}')
        except Exception:
            return e.code, {}
    except Exception as e:
        return 0, {'error': str(e)}


def stage():
    return http('GET', '/api/state')[1].get('ui', {}).get('stage', '?')


def wait(cond, s=15.0):
    t = time.time()
    while time.time() - t < s:
        if cond():
            return True
        time.sleep(0.1)
    return False


def main():
    os.environ['ROS_DOMAIN_ID'] = os.environ.get('TEST_DOMAIN', '63')
    rclpy.init()
    w = World()
    ex = rclpy.executors.MultiThreadedExecutor()
    ex.add_node(w)
    threading.Thread(target=ex.spin, daemon=True).start()
    tmp = tempfile.mkdtemp()
    env = dict(os.environ)
    procs = []

    def run(cmd, log):
        p = subprocess.Popen(cmd, env=env, stdout=open('/tmp/' + log, 'w'), stderr=subprocess.STDOUT, start_new_session=True)
        procs.append(p)
        return p
    seen = []
    try:
        run(['ros2', 'run', 'vision_face', 'vision_face', '--ros-args', '--params-file', WS + '/src/vision_face/config/vision_config.yaml',
             '-p', 'autonomous:=true', '-p', 'input_mode:=topic', '-p', 'input_source:=smoke/image', '-p', 'enable_stream:=false',
             '-p', 'show_window:=false', '-p', 'start_mode:=PAUSE'], 'help_vf.log')
        run(['ros2', 'run', 'raisa_control', 'mission_server', '--ros-args', '--params-file', WS + '/src/raisa_control/config/config.yaml',
             '-p', 'interactive.approach_timeout_s:=3.0', '-p', 'interactive.approach_hold_s:=0.3', '-p', 'interactive.result_hold_s:=1.5',
             '-p', 'interactive.arrived_hold_s:=1.0', '-p', 'interactive.wait_sender_s:=20.0', '-p', 'interactive.wait_receiver_s:=20.0'], 'help_ms.log')
        run(['ros2', 'run', 'raisa_web', 'raisa_web', '--ros-args', '-p', 'port:=%d' % PORT, '-p', 'data_file:=' + tmp + '/wp.json',
             '-p', 'patrol_check_url:=http://127.0.0.1:9/api/patrol', '-p', 'kiosk_enabled:=false'], 'help_web.log')
        print('1. panel, waypoints')
        check('panel up, mission_server and robot pose seen', wait(lambda: http('GET', '/api/state')[1].get('mission_server') and http('GET', '/api/state')[1].get('pose'), 25))
        check('vision_face is paused to start with', wait(lambda: w.mode == 'PAUSE' and w.vf_state == 'PAUSED', 10), '%s %s' % (w.mode, w.vf_state))
        check('help refused with no waypoint saved', http('POST', '/api/mission/start', {'type': 'help'})[0] == 409)
        for name, x, y in (('Pintu', 1.5, 1.0), ('Lab', 3.0, 2.0), ('Ruang Dosen', -1.0, 2.5)):
            assert http('POST', '/api/waypoints', {'name': name, 'x': x, 'y': y, 'yaw': 0.0})[0] == 200
        print('2. START MISSION: the robot waits for a raised hand and does not move')
        code, j = http('POST', '/api/mission/start', {'type': 'help'})
        check('help mission accepted', code == 200, str(j))
        check('stage SEARCH_HELP', wait(lambda: stage() == 'SEARCH_HELP', 10), stage())
        check('vision_face is in HAND mode', wait(lambda: w.mode == 'HAND', 6), w.mode)
        time.sleep(1.5)
        check('no goal while waiting', not w.goals)
        code, st = http('POST', '/api/mission/start', {'type': 'guide', 'dest': 'Lab'})
        check('a second mission is refused', code == 409)
        print('3. a hand is raised')
        w.raise_hand(1.5)
        check('stage APPROACH or already MENU', wait(lambda: stage() in ('APPROACH', 'MENU'), 8), stage())
        check('stage MENU with the choices', wait(lambda: stage() == 'MENU', 15), stage())
        ui = http('GET', '/api/state')[1]['ui']
        ids = [b['id'] for b in ui['buttons']]
        check('menu offers delivery, guide and cancel', ids == ['mode:delivery', 'mode:guide', 'cancel'], str(ids))
        print('4. the visitor picks guide -> a waypoint (buttons of the kiosk)')
        check('button mode:guide accepted', http('POST', '/api/mission/button', {'button': 'mode:guide'})[0] == 200)
        check('stage PICK_DEST', wait(lambda: stage() == 'PICK_DEST', 8), stage())
        ui = http('GET', '/api/state')[1]['ui']
        labels = [b['label'] for b in ui['buttons']]
        check('the saved waypoints are the choices', sorted(labels[:-1]) == ['Lab', 'Pintu', 'Ruang Dosen'], str(labels))
        idx = [b['id'] for b in ui['buttons'] if b['label'] == 'Lab'][0]
        check('pick Lab', http('POST', '/api/mission/button', {'button': idx})[0] == 200)
        check('the robot drives (stage GO)', wait(lambda: stage() == 'GO', 8), stage())
        check('arrives (ARRIVED)', wait(lambda: stage() == 'ARRIVED', 15), stage())
        check('goal = Lab', w.goals and abs(w.goals[-1][0] - 3.0) < 1e-6 and abs(w.goals[-1][1] - 2.0) < 1e-6, str(w.goals))
        check('vision_face was PAUSED when the goal was sent', w.unpaused_goals == 0, str(w.unpaused_goals))
        check('mission ends (DONE, then IDLE)', wait(lambda: stage() == 'IDLE', 20), stage())
        check('vision_face paused again after the mission', wait(lambda: w.mode == 'PAUSE', 6), w.mode)
        print('5. TERMINATE during the search')
        http('POST', '/api/mission/start', {'type': 'help'})
        check('SEARCH_HELP again', wait(lambda: stage() == 'SEARCH_HELP', 10), stage())
        check('cancel accepted', http('POST', '/api/mission/button', {'button': 'cancel'})[0] == 200)
        check('back to IDLE, vision paused, no goal sent', wait(lambda: stage() == 'IDLE' and w.mode == 'PAUSE', 15) and len(w.goals) == 1, '%s %s %s' % (stage(), w.mode, w.goals))
        print('6. delivery chosen from the menu')
        http('POST', '/api/mission/start', {'type': 'help'})
        wait(lambda: stage() == 'SEARCH_HELP', 10)
        w.raise_hand(1.5)
        check('MENU again', wait(lambda: stage() == 'MENU', 20), stage())
        http('POST', '/api/mission/button', {'button': 'mode:delivery'})
        check('PICK_SENDER', wait(lambda: stage() == 'PICK_SENDER', 8), stage())
        ui = http('GET', '/api/state')[1]['ui']
        by = {b['label']: b['id'] for b in ui['buttons']}
        http('POST', '/api/mission/button', {'button': by['Pintu']})
        check('PICK_RECEIVER without the sender in the list', wait(lambda: stage() == 'PICK_RECEIVER', 8) and 'Pintu' not in [b['label'] for b in http('GET', '/api/state')[1]['ui']['buttons']], stage())
        by = {b['label']: b['id'] for b in http('GET', '/api/state')[1]['ui']['buttons']}
        http('POST', '/api/mission/button', {'button': by['Lab']})
        check('AT_SENDER (the robot went to Pintu)', wait(lambda: stage() == 'AT_SENDER', 20), stage())
        http('POST', '/api/mission/button', {'button': 'sent'})
        check('AT_RECEIVER (the robot went to Lab)', wait(lambda: stage() == 'AT_RECEIVER', 20), stage())
        http('POST', '/api/mission/button', {'button': 'received'})
        check('DONE then IDLE', wait(lambda: stage() == 'IDLE', 20), stage())
        check('goals: Pintu then Lab, never with the vision running', [(round(a, 1), round(b, 1)) for a, b in w.goals[-2:]] == [(1.5, 1.0), (3.0, 2.0)] and w.unpaused_goals == 0, '%s %d' % (w.goals, w.unpaused_goals))
    finally:
        for p in procs:
            try:
                os.killpg(p.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        for p in procs:
            try:
                p.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
        rclpy.try_shutdown()
    print('\nALL OK' if not fails else '\nFAILED: ' + ', '.join(fails))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
