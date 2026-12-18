import json
import os
import signal
import struct
import threading
import urllib.error
import urllib.request
import zlib

import pytest

from raisa_web.kiosk import KioskWindow
from raisa_web.mapimg import grid_to_png
from raisa_web.server import make_server
from raisa_web.store import WaypointError, WaypointStore

WEB = os.path.join(os.path.dirname(__file__), '..', 'raisa_web', 'web')


# ---------------- store ----------------
def test_store_roundtrip_and_validation(tmp_path):
    p = str(tmp_path / 'wp.json')
    s = WaypointStore(p)
    w = s.upsert('Pengirim A', 1.5, -2.25, 7.0)                    # 7 rad wraps to (-pi, pi]
    assert abs(w['yaw']) <= 3.1416 and w['x'] == 1.5
    assert [x['name'] for x in WaypointStore(p).list()] == ['Pengirim A']   # persisted
    assert s.delete('Pengirim A') and not s.delete('Pengirim A')
    for bad in [('', 0, 0, 0), ('a' * 41, 0, 0, 0), ('<script>', 0, 0, 0), ('ok', float('nan'), 0, 0), ('ok', 0, 5000, 0),
                ('ok', '1', 0, 0), ('ok', True, 0, 0), (None, 0, 0, 0)]:
        with pytest.raises(WaypointError):
            s.upsert(*bad)


def test_store_survives_a_corrupt_file(tmp_path):
    p = tmp_path / 'wp.json'
    p.write_text('{ not json')
    s = WaypointStore(str(p))
    assert s.list() == []
    assert (tmp_path / 'wp.json.corrupt').exists()
    s.upsert('x', 0, 0, 0)
    assert len(WaypointStore(str(p)).list()) == 1


# ---------------- map image ----------------
def _decode(png):
    assert png[:8] == b'\x89PNG\r\n\x1a\n'
    pos, idat, w, h = 8, b'', 0, 0
    while pos < len(png):
        n, tag = struct.unpack('>I4s', png[pos:pos + 8])
        body = png[pos + 8:pos + 8 + n]
        assert zlib.crc32(tag + body) & 0xffffffff == struct.unpack('>I', png[pos + 8 + n:pos + 12 + n])[0]
        if tag == b'IHDR':
            w, h = struct.unpack('>II', body[:8])
        if tag == b'IDAT':
            idat += body
        pos += 12 + n
    raw = zlib.decompress(idat)
    return w, h, [raw[r * (w + 1) + 1:(r + 1) * (w + 1)] for r in range(h)]


def test_map_png_size_orientation_and_values():
    # 3 x 2 grid, row 0 (lowest y) = [free, occupied, unknown], row 1 = [occupied, free, free]
    png = grid_to_png(3, 2, [0, 100, -1, 100, 0, 0])
    w, h, rows = _decode(png)
    assert (w, h) == (3, 2)
    assert rows[1][1] == 20 and rows[1][2] == 205 and rows[1][0] > 240       # picture bottom row = grid row 0
    assert rows[0][0] == 20                                                  # picture top row = highest y
    with pytest.raises(ValueError):
        grid_to_png(3, 2, [0] * 5)


# ---------------- kiosk window ----------------
class FakeProc:
    def __init__(self):
        self.pid = 4242
        self.dead = False

    def poll(self):
        return 0 if self.dead else None


def test_kiosk_opens_once_closes_only_its_own_group():
    spawned, killed = [], []
    proc = FakeProc()

    def spawn(argv, **kw):
        spawned.append((argv, kw))
        return proc

    def killpg(pid, sig):
        killed.append((pid, sig))
        proc.dead = True

    k = KioskWindow('google-chrome-stable --kiosk --user-data-dir=/tmp/x {url}', spawn=spawn, killpg=killpg)
    assert k.open('http://127.0.0.1:8300/kiosk') and not k.open('http://127.0.0.1:8300/kiosk')   # idempotent
    argv, kw = spawned[0]
    assert argv[-1] == 'http://127.0.0.1:8300/kiosk' and '--kiosk' in argv and kw['start_new_session'] is True
    assert kw['env']['DISPLAY'] == ':0'
    assert k.alive() and k.close() and killed == [(4242, signal.SIGTERM)] and not k.alive()
    assert not k.close()                                                    # nothing to close any more


def test_kiosk_escalates_to_sigkill():
    proc = FakeProc()
    killed = []
    t = [0.0]

    def clock():
        t[0] += 1.0
        return t[0]

    k = KioskWindow('chrome {url}', spawn=lambda a, **kw: proc, killpg=lambda pid, sig: killed.append(sig), clock=clock)
    k.open('http://x')
    k.close(grace=2.0)
    assert killed == [signal.SIGTERM, signal.SIGKILL]


# ---------------- http server ----------------
class Backend:
    def __init__(self, tmp):
        self.store = WaypointStore(str(tmp / 'wp.json'))
        self.pressed, self.started = [], []

    def state(self):
        return {'ui': {'stage': 'IDLE'}, 'waypoints': self.store.list(), 'mission_server': True}

    def map_png(self):
        return grid_to_png(2, 2, [0, 0, 100, -1])

    def pose(self):
        return {'x': 1.0, 'y': 2.0, 'yaw': 0.5}

    def start_mission(self, body):
        self.started.append(body)
        return True, 'started'

    def press(self, b):
        self.pressed.append(b)
        return True, 'ok'


@pytest.fixture
def srv(tmp_path):
    b = Backend(tmp_path)
    s = make_server(b, WEB, '127.0.0.1', 0, '')
    threading.Thread(target=s.serve_forever, daemon=True).start()
    yield b, 'http://127.0.0.1:%d' % s.server_address[1]
    s.shutdown()
    s.server_close()


def call(url, method='GET', body=None, headers=None):
    h = dict(headers or {})
    data = None
    if body is not None:
        data = json.dumps(body).encode()
        h.setdefault('Content-Type', 'application/json')
    req = urllib.request.Request(url, data=data, method=method, headers=h)
    try:
        with urllib.request.urlopen(req, timeout=3) as r:
            return r.status, r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


OK = {'X-Raisa-Web': '1'}


def test_pages_state_and_map(srv):
    b, u = srv
    for path in ('/', '/admin', '/kiosk'):
        code, body = call(u + path)
        assert code == 200 and b'<html' in body
    assert json.loads(call(u + '/api/state')[1])['pin_required'] is False
    code, png = call(u + '/api/map.png')
    assert code == 200 and png[:4] == b'\x89PNG'
    assert call(u + '/logo-its-biru.png')[0] == 200
    assert call(u + '/logo-its-putih.png')[0] == 200
    assert call(u + '/logo-ce.png')[0] == 200
    assert call(u + '/fonts/its.woff')[0] == 200
    assert call(u + '/nope')[0] == 404


def test_csrf_header_is_required_for_every_write(srv):
    b, u = srv
    assert call(u + '/api/waypoints', 'POST', {'name': 'A', 'x': 1, 'y': 2, 'yaw': 0})[0] == 403          # no header
    assert call(u + '/api/mission/button', 'POST', {'button': 'cancel'})[0] == 403
    assert call(u + '/api/waypoints/A', 'DELETE')[0] == 403
    foreign = dict(OK, Origin='http://evil.example')                                                      # header but a foreign page
    assert call(u + '/api/mission/start', 'POST', {'type': 'guide'}, foreign)[0] == 403
    assert b.started == [] and b.pressed == []


def test_waypoints_buttons_and_start(srv):
    b, u = srv
    code, body = call(u + '/api/waypoints', 'POST', {'name': 'Pengirim A', 'x': 1.0, 'y': 2.0, 'yaw': 0.3}, OK)
    assert code == 200 and json.loads(body)['waypoint']['name'] == 'Pengirim A'
    assert call(u + '/api/waypoints', 'POST', {'name': '<b>', 'x': 1, 'y': 2}, OK)[0] == 400
    assert call(u + '/api/waypoints/here', 'POST', {'name': 'Robot here'}, OK)[0] == 200
    assert [w['name'] for w in b.store.list()] == ['Pengirim A', 'Robot here']
    assert call(u + '/api/waypoints/Pengirim%20A', 'DELETE', None, OK)[0] == 200
    assert call(u + '/api/waypoints/Pengirim%20A', 'DELETE', None, OK)[0] == 404
    assert call(u + '/api/mission/button', 'POST', {'button': 'sent'}, OK)[0] == 200 and b.pressed == ['sent']
    assert call(u + '/api/mission/button', 'POST', {'button': 'format-disk'}, OK)[0] == 400
    assert call(u + '/api/mission/start', 'POST', {'type': 'guide', 'dest': 'x'}, OK)[0] == 200 and b.started


def test_body_limits_and_garbage(srv):
    b, u = srv
    assert call(u + '/api/waypoints', 'POST', {'name': 'A' * 6000, 'x': 0, 'y': 0}, OK)[0] == 400
    req = urllib.request.Request(u + '/api/waypoints', data=b'not json', method='POST', headers=dict(OK))
    with pytest.raises(urllib.error.HTTPError) as e:
        urllib.request.urlopen(req, timeout=3)
    assert e.value.code == 400
    assert call(u + '/api/waypoints', 'POST', [1, 2], OK)[0] == 400


def test_pin_protects_admin_but_not_the_visitor_buttons(tmp_path):
    b = Backend(tmp_path)
    s = make_server(b, WEB, '127.0.0.1', 0, 'sesame')
    threading.Thread(target=s.serve_forever, daemon=True).start()
    u = 'http://127.0.0.1:%d' % s.server_address[1]
    try:
        assert json.loads(call(u + '/api/state')[1])['pin_required'] is True
        assert call(u + '/api/waypoints', 'POST', {'name': 'A', 'x': 1, 'y': 2, 'yaw': 0}, OK)[0] == 401
        assert call(u + '/api/waypoints', 'POST', {'name': 'A', 'x': 1, 'y': 2, 'yaw': 0}, dict(OK, **{'X-Pin': 'wrong'}))[0] == 401
        assert call(u + '/api/waypoints', 'POST', {'name': 'A', 'x': 1, 'y': 2, 'yaw': 0}, dict(OK, **{'X-Pin': 'sesame'}))[0] == 200
        assert call(u + '/api/mission/button', 'POST', {'button': 'sent'}, OK)[0] == 200      # local visitor button, no pin needed
    finally:
        s.shutdown()
        s.server_close()


def test_default_kiosk_command_never_triggers_the_keyring_prompt():
    from raisa_web.kiosk import DEFAULT_COMMAND
    argv = KioskWindow(DEFAULT_COMMAND).build('http://127.0.0.1:8300/kiosk')
    assert '--password-store=basic' in argv and '--kiosk' in argv and argv[-1].endswith('/kiosk')
    assert '--user-data-dir=/tmp/raisa-kiosk-ui' in argv          # its own profile, never the other kiosks'


def test_help_mission_buttons_are_validated(srv):
    b, u = srv
    for btn in ('mode:delivery', 'mode:guide', 'wp:0', 'wp:11'):
        assert call(u + '/api/mission/button', 'POST', {'button': btn}, OK)[0] == 200, btn
    assert b.pressed == ['mode:delivery', 'mode:guide', 'wp:0', 'wp:11']
    for btn in ('wp:', 'wp:123', 'mode:other', 'wp:-1', 'WP:1', '../x', 5, None, ['cancel']):
        assert call(u + '/api/mission/button', 'POST', {'button': btn}, OK)[0] == 400, btn
    assert len(b.pressed) == 4
    assert call(u + '/api/mission/start', 'POST', {'type': 'help'}, OK)[0] == 200
