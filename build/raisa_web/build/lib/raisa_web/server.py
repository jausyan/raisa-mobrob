"""HTTP side of the panel. No ROS here, so it can be tested alone: everything robot-related goes through a `backend` object.

Who may do what
  anyone that can reach the port : read the state, the map, the pages
  localhost (the kiosk itself, or an SSH tunnel) : press the visitor buttons (KIRIM / SELESAI / MULAI / BATAL)
  admin (waypoints, start a mission) : localhost when no PIN is set; with a PIN (header X-Pin) from anywhere
  every POST / DELETE : must carry X-Raisa-Web: 1 and, if an Origin is sent, it must be this very host (blocks CSRF from other web pages)
"""
import hmac
import json
import os
import re
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

MAX_BODY = 4096
# visitor buttons: the fixed ones, the help menu (mode:...) and the waypoint choices of the help mission (wp:<index>)
BUTTON_RE = re.compile(r'^(start|sent|received|cancel|mode:(delivery|guide)|wp:\d{1,2})$')
LOCAL = ('127.0.0.1', '::1', '::ffff:127.0.0.1')


def make_server(backend, web_dir, bind='127.0.0.1', port=8300, pin=''):
    pages = {'/': 'admin.html', '/admin': 'admin.html', '/kiosk': 'kiosk.html'}
    assets = {
        '/logo-its-biru.png': ('logo-its-biru.png', 'image/png'),
        '/logo-its-putih.png': ('logo-its-putih.png', 'image/png'),
        '/logo-ce.png': ('logo-ce.png', 'image/png'),
        '/fonts/its.woff': ('its.woff', 'font/woff'),
    }

    class Handler(BaseHTTPRequestHandler):
        server_version = 'raisa_web'
        protocol_version = 'HTTP/1.1'

        def log_message(self, fmt, *args):             # quiet: the node logs what matters
            pass

        # ---- helpers ----
        def _send(self, code, body, ctype='application/json'):
            if isinstance(body, (dict, list)):
                body = json.dumps(body).encode()
            elif isinstance(body, str):
                body = body.encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Content-Security-Policy', "default-src 'self'; img-src 'self' data:; style-src 'self' 'unsafe-inline'; script-src 'self' 'unsafe-inline'")
            self.end_headers()
            self.wfile.write(body)

        def _err(self, code, msg):
            self._send(code, {'ok': False, 'error': msg})

        def _is_local(self):
            return self.client_address[0] in LOCAL

        def _csrf_ok(self):
            if self.headers.get('X-Raisa-Web') != '1':
                return False
            origin = self.headers.get('Origin')
            if origin:
                host = self.headers.get('Host', '')
                return urllib.parse.urlparse(origin).netloc == host
            return True

        def _admin_ok(self):
            if pin:
                return hmac.compare_digest(self.headers.get('X-Pin', ''), pin)
            return self._is_local()

        def _body(self):
            n = int(self.headers.get('Content-Length') or 0)
            if n > MAX_BODY:
                return None
            raw = self.rfile.read(n) if n else b'{}'
            try:
                j = json.loads(raw or b'{}')
            except ValueError:
                return None
            return j if isinstance(j, dict) else None

        # ---- GET ----
        def do_GET(self):
            path = urllib.parse.urlparse(self.path).path
            if path in pages:
                with open(os.path.join(web_dir, pages[path]), 'rb') as f:
                    return self._send(200, f.read(), 'text/html; charset=utf-8')
            if path in assets:
                fname, ctype = assets[path]
                with open(os.path.join(web_dir, fname), 'rb') as f:
                    return self._send(200, f.read(), ctype)
            if path == '/api/state':
                st = backend.state()
                st['pin_required'] = bool(pin)
                return self._send(200, st)
            if path == '/api/map.png':
                png = backend.map_png()
                return self._send(200, png, 'image/png') if png else self._err(404, 'no map yet')
            if path == '/api/person_front.mjpeg':
                return self._stream_front_mjpeg()
            return self._err(404, 'not found')

        def _stream_front_mjpeg(self):
            acq = getattr(backend, 'acquire_debug_stream', None)
            rel = getattr(backend, 'release_debug_stream', None)
            wait_fn = getattr(backend, 'wait_debug_jpeg', None)
            stop_fn = getattr(backend, 'stream_stopped', lambda: False)
            if not (acq and rel and wait_fn):
                return self._err(404, 'video stream unavailable')
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            acq()
            seq = -1
            try:
                while not stop_fn():
                    new_seq, jpeg = wait_fn(seq, 0.5)
                    if jpeg is None or new_seq == seq:
                        continue
                    seq = new_seq
                    hdr = b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' + str(len(jpeg)).encode() + b'\r\n\r\n'
                    self.wfile.write(hdr + jpeg + b'\r\n')
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                return
            finally:
                rel()

        # ---- POST / DELETE ----
        def _guard(self, admin):
            if not self._csrf_ok():
                self._err(403, 'missing X-Raisa-Web header or foreign origin')
                return False
            if admin and not self._admin_ok():
                self._err(401 if pin else 403, 'admin only' + (' (X-Pin)' if pin else ' (localhost)'))
                return False
            if not admin and not (self._is_local() or self._admin_ok()):
                self._err(403, 'localhost only')
                return False
            return True

        def do_POST(self):
            path = urllib.parse.urlparse(self.path).path
            admin = path in ('/api/waypoints', '/api/waypoints/here', '/api/mission/start')
            if path not in ('/api/waypoints', '/api/waypoints/here', '/api/mission/start', '/api/mission/button'):
                return self._err(404, 'not found')
            if not self._guard(admin):
                return
            body = self._body()
            if body is None:
                return self._err(400, 'body must be a small JSON object')
            try:
                if path == '/api/waypoints':
                    w = backend.store.upsert(body.get('name'), body.get('x'), body.get('y'), body.get('yaw', 0.0))
                    return self._send(200, {'ok': True, 'waypoint': w})
                if path == '/api/waypoints/here':
                    p = backend.pose()
                    if not p:
                        return self._err(409, 'no robot pose yet (is reeman_bridge running?)')
                    w = backend.store.upsert(body.get('name'), p['x'], p['y'], p['yaw'])
                    return self._send(200, {'ok': True, 'waypoint': w})
                if path == '/api/mission/start':
                    ok, msg = backend.start_mission(body)
                    return self._send(200 if ok else 409, {'ok': ok, 'message': msg})
                b = body.get('button')
                if not isinstance(b, str) or not BUTTON_RE.match(b):
                    return self._err(400, 'unknown button')
                ok, msg = backend.press(b)
                return self._send(200 if ok else 409, {'ok': ok, 'message': msg})
            except ValueError as e:                    # WaypointError is a ValueError
                return self._err(400, str(e))

        def do_DELETE(self):
            path = urllib.parse.urlparse(self.path).path
            prefix = '/api/waypoints/'
            if not path.startswith(prefix):
                return self._err(404, 'not found')
            if not self._guard(True):
                return
            name = urllib.parse.unquote(path[len(prefix):])
            if backend.store.delete(name):
                return self._send(200, {'ok': True})
            return self._err(404, 'no such waypoint')

    return ThreadingHTTPServer((bind, port), Handler)
