"""ROS 2 glue of the panel: pose / map / mission UI in, mission command / button / stop out, and the kiosk window."""
import json
import math
import os
import signal
import threading
import time
import urllib.request

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Empty, String

from .kiosk import DEFAULT_COMMAND, KioskWindow
from .mapimg import grid_to_png
from .server import make_server
from .store import WaypointStore

IDLE_STAGES = ('', 'IDLE')


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Panel(Node):
    def __init__(self):
        super().__init__('raisa_web')
        self.port = int(self.declare_parameter('port', 8300).value)
        self.bind = str(self.declare_parameter('bind', '127.0.0.1').value)
        self.pin = str(self.declare_parameter('pin', '').value) or os.environ.get('RAISA_WEB_PIN', '')
        data = os.path.expanduser(str(self.declare_parameter('data_file', '~/.local/share/raisa_web/waypoints.json').value))
        self.kiosk_enabled = bool(self.declare_parameter('kiosk_enabled', False).value)
        self.kiosk_close_delay = float(self.declare_parameter('kiosk_close_delay_s', 1.0).value)
        self.stale_s = float(self.declare_parameter('ui_stale_s', 5.0).value)
        self.patrol_url = str(self.declare_parameter('patrol_check_url', 'http://127.0.0.1:8080/api/patrol').value)
        self.web_dir = str(self.declare_parameter('web_dir', '').value)
        if not self.web_dir:
            from ament_index_python.packages import get_package_share_directory
            self.web_dir = os.path.join(get_package_share_directory('raisa_web'), 'web')
        self.kiosk = KioskWindow(str(self.declare_parameter('kiosk_command', DEFAULT_COMMAND).value),
                                 display=str(self.declare_parameter('display', ':0').value))
        self.kiosk_url = 'http://127.0.0.1:%d/kiosk' % self.port
        self.store = WaypointStore(data)

        self._lock = threading.Lock()
        self._ui = {'stage': 'IDLE'}
        self._ui_rx = 0.0
        self._pose = None
        self._pose_rx = 0.0
        self._grid = None
        self._png = None
        self._person_front = None
        self._person_front_rx = 0.0
        self._dbg_cond = threading.Condition(self._lock)
        self._dbg_clients = 0
        self._dbg_sub = None
        self._dbg_jpeg = None
        self._dbg_seq = 0
        self._stop_stream = False
        self._idle_since = time.monotonic()

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PoseStamped, 'reeman/pose', self._on_pose, 10)
        self.create_subscription(OccupancyGrid, 'reeman/map', self._on_map, latched)
        self.create_subscription(String, 'mission/ui', self._on_ui, 10)
        self.create_subscription(String, 'person_front/state', self._on_person_front, 10)
        self.cmd_pub = self.create_publisher(String, 'mission/command', 10)
        self.btn_pub = self.create_publisher(String, 'mission/button', 10)
        self.stop_pub = self.create_publisher(Empty, 'mission/stop', 10)
        self.create_timer(0.5, self._kiosk_tick)
        self.get_logger().info('panel on http://%s:%d  (admin: /  kiosk: /kiosk)  waypoints: %s  kiosk window: %s  pin: %s' % (
            self.bind, self.port, data, 'ON' if self.kiosk_enabled else 'off', 'set' if self.pin else 'none (admin = localhost only)'))

    # ---- ROS callbacks ----
    def _on_pose(self, m):
        with self._lock:
            self._pose = {'x': m.pose.position.x, 'y': m.pose.position.y, 'yaw': yaw_of(m.pose.orientation)}
            self._pose_rx = time.monotonic()

    def _on_map(self, m):
        try:
            png = grid_to_png(m.info.width, m.info.height, m.data)
        except ValueError:
            return
        with self._lock:
            self._grid = {'width': m.info.width, 'height': m.info.height, 'resolution': m.info.resolution,
                          'origin_x': m.info.origin.position.x, 'origin_y': m.info.origin.position.y}
            self._png = png

    def _on_ui(self, m):
        try:
            ui = json.loads(m.data)
        except ValueError:
            return
        if isinstance(ui, dict):
            with self._lock:
                self._ui = ui
                self._ui_rx = time.monotonic()

    def _on_person_front(self, m):
        try:
            pf = json.loads(m.data)
        except ValueError:
            return
        if isinstance(pf, dict):
            with self._lock:
                self._person_front = pf
                self._person_front_rx = time.monotonic()

    def _on_debug_image(self, m):
        data = bytes(m.data)
        if not data:
            return
        with self._dbg_cond:
            self._dbg_jpeg = data
            self._dbg_seq += 1
            self._dbg_cond.notify_all()

    def acquire_debug_stream(self):
        with self._lock:
            self._dbg_clients += 1
            if self._dbg_sub is None:
                self._dbg_sub = self.create_subscription(
                    CompressedImage, 'person_front/debug_image', self._on_debug_image, qos_profile_sensor_data
                )

    def release_debug_stream(self):
        sub_to_drop = None
        with self._lock:
            self._dbg_clients = max(0, self._dbg_clients - 1)
            if self._dbg_clients == 0 and self._dbg_sub is not None:
                sub_to_drop = self._dbg_sub
                self._dbg_sub = None
        if sub_to_drop is not None:
            self.destroy_subscription(sub_to_drop)

    def wait_debug_jpeg(self, last_seq, timeout=0.5):
        with self._dbg_cond:
            if self._dbg_seq == last_seq and not self._stop_stream:
                self._dbg_cond.wait(timeout=timeout)
            return self._dbg_seq, self._dbg_jpeg

    def stream_stopped(self):
        return self._stop_stream

    # ---- what the HTTP side asks for ----
    def _ui_now(self):
        with self._lock:
            age = time.monotonic() - self._ui_rx if self._ui_rx else None
            ui = dict(self._ui)
        server_ok = age is not None and age < self.stale_s
        if not server_ok:
            ui = {'stage': 'IDLE'}
        return ui, server_ok, age

    def state(self):
        ui, server_ok, age = self._ui_now()
        with self._lock:
            pose = dict(self._pose) if self._pose else None
            pose_age = time.monotonic() - self._pose_rx if self._pose else None
            grid = dict(self._grid) if self._grid else None
            pf_fresh = self._person_front is not None and (time.monotonic() - self._person_front_rx) < 3.0
            person_front = dict(self._person_front) if pf_fresh else None
        return {'ui': ui, 'active': ui.get('stage', 'IDLE') not in IDLE_STAGES, 'mission_server': server_ok,
                'pose': pose, 'pose_age': pose_age, 'map': grid, 'waypoints': self.store.list(),
                'person_front': person_front,
                'kiosk': {'enabled': self.kiosk_enabled, 'open': self.kiosk.alive()}}

    def map_png(self):
        with self._lock:
            return self._png

    def pose(self):
        with self._lock:
            fresh = self._pose and time.monotonic() - self._pose_rx < 3.0
            return dict(self._pose) if fresh else None

    def _patrol_running(self):
        if not self.patrol_url:
            return False
        try:
            with urllib.request.urlopen(self.patrol_url, timeout=1.5) as r:
                return bool(json.loads(r.read()).get('running'))
        except Exception:                               # raisa-agent absent or different: nothing to conflict with
            return False

    def start_mission(self, body):
        ui, server_ok, _ = self._ui_now()
        if not server_ok:
            return False, 'mission_server is not running (ros2 run raisa_control mission_server)'
        if ui.get('stage', 'IDLE') not in IDLE_STAGES:
            return False, 'a mission is already running'
        if not self.pose():
            return False, 'no robot pose (is reeman_bridge running and the base reachable?)'
        if self._patrol_running():
            return False, 'the robot agent is patrolling: stop the patrol first (one writer to the base at a time)'
        kind = body.get('type')

        def wp(key, required=True):
            name = body.get(key)
            if not name:
                if required:
                    raise KeyError(key)
                return None
            w = self.store.get(name)
            if not w:
                raise LookupError('no waypoint named %r' % name)
            return w
        try:
            if kind == 'delivery':
                cmd = {'type': 'delivery', 'sender': wp('sender'), 'receiver': wp('receiver')}
                if cmd['sender']['name'] == cmd['receiver']['name']:
                    return False, 'sender and receiver must be different waypoints'
            elif kind == 'guide':
                cmd = {'type': 'guide', 'dest': wp('dest')}
            elif kind == 'help':
                # the visitor picks from these on the kiosk after raising a hand; the robot does not move before that
                wps = sorted(self.store.list(), key=lambda w: w['name'])[:12]
                if not wps:
                    return False, 'save at least one waypoint first (the visitor chooses among them)'
                cmd = {'type': 'help', 'waypoints': wps}
            else:
                return False, 'type must be delivery, guide or help'
            home = wp('home', required=False)
            if home:
                cmd['home'] = home
        except KeyError as e:
            return False, 'missing %s' % e
        except LookupError as e:
            return False, str(e)
        m = String()
        m.data = json.dumps(cmd)
        self.cmd_pub.publish(m)
        self.get_logger().info('mission/command: %s' % kind)
        return True, '%s started' % kind

    def press(self, button):
        ui, server_ok, _ = self._ui_now()
        if ui.get('stage', 'IDLE') in IDLE_STAGES:
            return False, 'no mission is running'
        m = String()
        m.data = button
        self.btn_pub.publish(m)
        if button == 'cancel':
            self.stop_pub.publish(Empty())
        self.get_logger().info('button: %s' % button)
        return True, 'ok'

    # ---- the third kiosk window: open while a mission shows something, close when it is idle ----
    def _kiosk_tick(self):
        if not self.kiosk_enabled:
            return
        ui, _, _ = self._ui_now()
        if ui.get('stage', 'IDLE') not in IDLE_STAGES:
            self._idle_since = None
            if not self.kiosk.alive():
                self.kiosk.open(self.kiosk_url)
                self.get_logger().info('kiosk window opened')
        else:
            if self._idle_since is None:
                self._idle_since = time.monotonic()
            if self.kiosk.alive() and time.monotonic() - self._idle_since >= self.kiosk_close_delay:
                self.kiosk.close()
                self.get_logger().info('kiosk window closed')

    def shutdown(self):
        with self._dbg_cond:
            self._stop_stream = True
            self._dbg_cond.notify_all()
        self.kiosk.close()


def main():
    rclpy.init()
    node = Panel()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))   # ros2 run / systemd stop: close the kiosk window too
    httpd = make_server(node, node.web_dir, node.bind, node.port, node.pin)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()
        node.shutdown()
        rclpy.try_shutdown()
