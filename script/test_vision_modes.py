#!/usr/bin/env python3
"""Local end-to-end test of the vision orders + the hand trigger, no robot and no camera.
Starts the real vision_face (input_mode topic, synthetic frames) and the real hand_node (MediaPipe + hand_model.pkl) on a private
ROS domain, sends orders on /vision/order and checks modes, frames and the trigger. Run:  script/test_vision_modes.sh"""
import json
import os
import signal
import subprocess
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HAND_PY = os.environ.get('HAND_PYTHONPATH', os.path.expanduser('~/Documents/project/handpose/venv/lib/python3.10/site-packages'))   # '' on the robot
HAND_MODEL = os.environ.get('HAND_MODEL', WS + '/models/hand_model.npz')
fails = []


def check(name, ok, info=''):
    print(('  ok   ' if ok else '  FAIL ') + name + ('  [%s]' % info if info and not ok else ''))
    if not ok:
        fails.append(name)


class T(Node):
    def __init__(self):
        super().__init__('mode_test')
        self.order = self.create_publisher(String, '/vision/order', 10)
        self.hand = self.create_publisher(String, 'vision_face/hand', 10)
        self.img = self.create_publisher(Image, 'smoke/image', qos_profile_sensor_data)
        self.state = ''
        self.mode = ''
        self.gate = ''
        self.triggers = []
        self.frames = 0
        self.hand_msgs = []
        self.create_subscription(String, 'vision_face/state', lambda m: setattr(self, 'state', m.data), 10)
        self.create_subscription(String, 'vision_face/mode', lambda m: setattr(self, 'mode', m.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, 'vision_face/gate', lambda m: setattr(self, 'gate', m.data), 10)
        self.create_subscription(String, 'vision_face/trigger', lambda m: self.triggers.append(m.data), 10)
        self.create_subscription(CompressedImage, 'vision_face/hand_frame', self.on_frame, qos_profile_sensor_data)
        self.create_subscription(String, 'vision_face/hand', lambda m: self.hand_msgs.append(m.data), 10)
        self.create_timer(0.1, self.send_frame)
        self.jpeg_ok = True

    def on_frame(self, m):
        self.frames += 1
        if cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR) is None:
            self.jpeg_ok = False

    def send_frame(self):                      # a flat grey picture: no face, no hand
        m = Image()
        m.header.stamp = self.get_clock().now().to_msg()
        m.height, m.width, m.encoding, m.step = 180, 320, 'bgr8', 320 * 3
        m.data = (np.full((180, 320, 3), 90, np.uint8)).tobytes()
        self.img.publish(m)

    def say(self, text):
        self.order.publish(String(data=text))

    def fake_hand(self, label, conf, seconds, hz=10):
        end = time.time() + seconds
        while time.time() < end:
            j = {'stamp': time.time(), 'present': label is not None}
            if label:
                j.update(label=label, confidence=conf)
            self.hand.publish(String(data=json.dumps(j)))
            time.sleep(1.0 / hz)


def wait(cond, s=6.0):
    t = time.time()
    while time.time() - t < s:
        if cond():
            return True
        time.sleep(0.05)
    return False


def main():
    domain = os.environ.get('TEST_DOMAIN', '92')
    os.environ['ROS_DOMAIN_ID'] = domain
    rclpy.init()
    n = T()
    ex = rclpy.executors.MultiThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    env = dict(os.environ)
    procs = []
    try:
        vf = subprocess.Popen(['ros2', 'run', 'vision_face', 'vision_face', '--ros-args', '--params-file',
                               WS + '/src/vision_face/config/vision_config.yaml', '-p', 'autonomous:=true', '-p', 'input_mode:=topic',
                               '-p', 'input_source:=smoke/image', '-p', 'enable_stream:=false', '-p', 'show_window:=false'],
                              env=env, stdout=open('/tmp/vf_modes.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
        procs.append(vf)
        print('1. start')
        check('vision_face starts in FACE mode', wait(lambda: n.mode == 'FACE', 10), n.mode)
        check('state is a face state, not PAUSED/HAND', wait(lambda: n.state not in ('', 'PAUSED', 'HAND_WAIT'), 5), n.state)

        print('2. PAUSE: nothing is processed')
        n.say('RAISA-GO:VISION-PAUSE')
        check('mode PAUSE', wait(lambda: n.mode == 'PAUSE'), n.mode)
        check('state PAUSED', wait(lambda: n.state == 'PAUSED'), n.state)
        f0 = n.frames
        time.sleep(1.0)
        check('no hand frames in PAUSE', n.frames == f0)
        n.fake_hand('Kertas', 0.99, 1.5)
        check('a paper in PAUSE does nothing', n.mode == 'PAUSE' and not n.triggers, '%s %s' % (n.mode, n.triggers))

        print('3. HAND mode: frames flow, the face pipeline is off')
        n.say('raisa-go:vision-hand')
        check('mode HAND', wait(lambda: n.mode == 'HAND'), n.mode)
        check('state HAND_WAIT', wait(lambda: n.state == 'HAND_WAIT'), n.state)
        check('JPEG frames arrive on vision_face/hand_frame', wait(lambda: n.frames > f0 + 5, 12) and n.jpeg_ok, '%d' % (n.frames - f0))
        check('gate says MODE (the servo is held)', wait(lambda: n.gate == 'MODE'), n.gate)

        print('4. only paper triggers, and only after the hold time')
        n.fake_hand('Batu', 0.99, 2.0)
        n.fake_hand('Gunting', 0.99, 2.0)
        n.fake_hand('Kertas', 0.5, 2.0)
        n.fake_hand('Kertas', 0.99, 0.4)
        n.fake_hand(None, 0, 0.5)
        check('rock / scissors / weak / too-short paper: no trigger, still HAND', not n.triggers and n.mode == 'HAND', '%s %s' % (n.mode, n.triggers))
        n.fake_hand('Kertas', 0.97, 1.2)
        check('paper held 1.2 s: trigger event', wait(lambda: n.triggers == ['HAND:Kertas']), str(n.triggers))
        check('the vision changed to FACE', wait(lambda: n.mode == 'FACE'), n.mode)
        check('face servoing state again', wait(lambda: n.state not in ('HAND_WAIT', 'PAUSED'), 4), n.state)
        f1 = n.frames
        time.sleep(1.0)
        check('hand frames stop in FACE mode', n.frames == f1)
        n.fake_hand('Kertas', 0.99, 2.0)
        check('paper in FACE mode is ignored (no second trigger)', n.triggers == ['HAND:Kertas'], str(n.triggers))

        print('5. orders: start, acks, unknown')
        n.say('RAISA-GO:VISION-BANANA'); n.say('ACK:RAISA-GO:VISION-PAUSE'); n.say('hello'); n.say('UAV-GO:VISION-PAUSE')
        time.sleep(0.8)
        check('unknown / ack / drone orders change nothing', n.mode == 'FACE', n.mode)
        n.say('RAISA-GO')
        time.sleep(0.5)
        check('plain RAISA-GO while running is ignored', n.mode == 'FACE')
        n.say('MISSION-DONE')
        check('MISSION-DONE pauses', wait(lambda: n.mode == 'PAUSE'), n.mode)
        n.say('RAISA-GO')
        check('plain RAISA-GO starts it again (FACE)', wait(lambda: n.mode == 'FACE'), n.mode)

        print('6. the real hand_node (MediaPipe + hand_model.pkl) on the same frames')
        hn = subprocess.Popen(['ros2', 'run', 'vision_hand', 'hand_node', '--ros-args', '--params-file', WS + '/src/vision_hand/config/hand.yaml', '-p', 'model_path:=' + HAND_MODEL],
                              env=dict(env, PYTHONPATH=(HAND_PY + ':' if HAND_PY else '') + env.get('PYTHONPATH', '')),
                              stdout=open('/tmp/hand_node.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
        procs.append(hn)
        time.sleep(4.0)                        # model + MediaPipe load
        n.hand_msgs.clear()
        n.say('RAISA-GO:VISION-HAND')
        check('hand_node answers every frame', wait(lambda: len(n.hand_msgs) >= 8, 30), '%d msgs' % len(n.hand_msgs))
        ok = all(json.loads(m).get('present') is False for m in n.hand_msgs)
        check('a flat picture has no hand: present false', ok and len(n.hand_msgs) > 0, str(n.hand_msgs[:2]))
        n.say('RAISA-GO:VISION-PAUSE')
        time.sleep(1.0)
        n.hand_msgs.clear()
        time.sleep(1.5)
        check('PAUSE: the classifier gets no frames, so it publishes nothing', len(n.hand_msgs) == 0, '%d' % len(n.hand_msgs))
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
