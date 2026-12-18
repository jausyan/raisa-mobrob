#!/usr/bin/env python3
"""Mock of the Reeman SLAM web API (subset) so the ROS 2 stack can be tested without the robot.
World (metres, 'map' frame): 10x6 room, one static pillar, one person walking across the robot's path.
The mock robot drives straight to the goal at min(max_speed, 0.8); like the real one it knows nothing
about social rules -- that is the supervisor's job.  Laser = world points within 8 m (no occlusion)."""
import base64, json, math, os, struct, sys, threading, time, zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8080
lock = threading.Lock()
S = dict(x=0.0, y=0.0, th=0.0, vx=0.0, vth=0.0, max_speed=0.8, goal=None, res=0, t_goal=0.0, cmd_t=0.0,
         px=5.0, py=-2.5, pdir=1.0, mode=2, maps=['map_0'])
WAYPOINTS = {'A': (2.0, 0.0, 0.0), 'B': (6.0, 1.5, 1.57), 'C': (7.0, -1.5, 3.14), 'dock': (0.0, 0.0, 0.0)}

def circle(cx, cy, r, n):
    return [(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n)) for k in range(n)]

def line(x0, y0, x1, y1, step=0.05):
    n = max(1, int(math.hypot(x1 - x0, y1 - y0) / step))
    return [(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n) for k in range(n + 1)]

STATIC = (line(-1, -3, 9, -3) + line(9, -3, 9, 3) + line(9, 3, -1, 3) + line(-1, 3, -1, -3) + circle(4.0, 2.0, 0.15, 12))

def sim():
    last = time.time()
    while True:
        time.sleep(0.02); now = time.time(); dt = now - last; last = now
        with lock:
            S['py'] += S['pdir'] * 0.5 * dt                     # person walks along x=5, y in [-2.5, 2.5]
            if abs(S['py']) > 2.5: S['pdir'] *= -1
            if S['goal'] is not None and S['res'] in (6, 1):
                if S['res'] == 6 and now - S['t_goal'] > 0.5: S['res'] = 1
                if S['res'] == 1:
                    gx, gy, gth = S['goal']; d = math.hypot(gx - S['x'], gy - S['y'])
                    if d < 0.1: S['res'] = 3; S['vx'] = 0.0; S['th'] = gth
                    else:
                        v = min(S['max_speed'], 0.8); S['th'] = math.atan2(gy - S['y'], gx - S['x']); S['vx'] = v
                        S['x'] += v * math.cos(S['th']) * dt; S['y'] += v * math.sin(S['th']) * dt
            else:
                S['vx'] = 0.0
                if now - S['cmd_t'] < 0.5:                       # teleop via /cmd/speed
                    S['th'] += S['vth'] * dt; S['vx'] = S['cmd_vx']
                    S['x'] += S['vx'] * math.cos(S['th']) * dt; S['y'] += S['vx'] * math.sin(S['th']) * dt

def make_map(res=0.05, ox=-2.0, oy=-4.0, W=260, H=160):
    """Room walls from STATIC as an RGB PNG using the robot's colours; row 0 = top."""
    px = [[(228, 235, 250)] * W for _ in range(H)]
    for (x, y) in STATIC[:-12]:
        c, r = int((x - ox) / res), H - 1 - int((y - oy) / res)
        if 0 <= c < W and 0 <= r < H: px[r][c] = (17, 23, 37)
    raw = b''.join(b'\x00' + bytes(v for p in row for v in p) for row in px)
    def chunk(t, d): return struct.pack('>I', len(d)) + t + d + struct.pack('>I', zlib.crc32(t + d) & 0xffffffff)
    png = b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', W, H, 8, 2, 0, 0, 0)) + chunk(b'IDAT', zlib.compress(raw)) + chunk(b'IEND', b'')
    return {'width': W, 'height': H, 'resolution': res, 'origin_x': ox, 'origin_y': oy, 'image_url': 'data:image/png;base64,' + base64.b64encode(png).decode()}

class H(BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def _send(self, obj):
        b = json.dumps(obj).encode()
        self.send_response(200); self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(b))); self.end_headers(); self.wfile.write(b)
    def do_GET(self):
        with lock:
            if self.path == '/reeman/pose': return self._send({'x': S['x'], 'y': S['y'], 'theta': S['th']})
            if self.path == '/reeman/speed': return self._send({'vx': S['vx'], 'vth': S['vth']})
            if self.path == '/reeman/current_version': return self._send({'version': 'mock'})
            if self.path == '/reeman/base_encode': return self._send({'battery': 92, 'chargeFlag': 1, 'emergencyButton': 0 if os.environ.get('MOCK_ESTOP') else 1})
            if self.path == '/reeman/map': return self._send(make_map())
            if self.path == '/reeman/get_mode': return self._send({'mode': S['mode']})
            if self.path == '/reeman/current_map': return self._send({'alias': S['maps'][-1], 'name': S['maps'][-1]})
            if self.path == '/reeman/history_map': return self._send({'maps': S['maps']})
            if self.path == '/reeman/position':
                return self._send({'waypoints': [{'name': k, 'type': 'charge' if k == 'dock' else 'normal', 'pose': {'x': v[0], 'y': v[1], 'theta': v[2]}} for k, v in WAYPOINTS.items()]})
            if self.path == '/reeman/nav_status' and S['res'] == 0 and S['goal'] is None:
                self.send_response(500); self.end_headers(); self.wfile.write(b'{"error":"Internal service error.","error_code":"004"}'); return
            if self.path in ('/robot/nav_status', '/reeman/nav_status'):
                g = S['goal']; d = math.hypot(g[0] - S['x'], g[1] - S['y']) if g else 0
                return self._send({'res': S['res'], 'reason': 0, 'goal': 'xy', 'dist': d, 'mileage': 0})
            if self.path == '/reeman/global_plan':
                g = S['goal']
                return self._send({'coordinates': [list(p) for p in line(S['x'], S['y'], g[0], g[1], 0.3)] if g else []})
            if self.path == '/reeman/laser':
                pts = STATIC + circle(S['px'], S['py'], 0.15, 12)
                pts = [list(p) for p in pts if math.hypot(p[0] - S['x'], p[1] - S['y']) < 8.0]
                return self._send({'coordinates': pts})
        self.send_error(404)
    def do_POST(self):
        n = int(self.headers.get('Content-Length', 0)); body = json.loads(self.rfile.read(n) or b'{}')
        with lock:
            if self.path == '/cmd/nav':
                S['goal'] = (body['x'], body['y'], body.get('theta', 0.0)); S['res'] = 6; S['t_goal'] = time.time()
            elif self.path == '/cmd/nav_name':
                if body.get('point') not in WAYPOINTS: S['res'] = 6; return self._send({'status': 'error'})
                S['goal'] = WAYPOINTS[body['point']]; S['res'] = 6; S['t_goal'] = time.time()
            elif self.path == '/cmd/set_mode': S['mode'] = int(body['mode']); print('mode ->', S['mode'], flush=True)
            elif self.path == '/cmd/save_map': S['maps'].append('map_%d' % len(S['maps'])); print('map saved', S['maps'][-1], flush=True)
            elif self.path == '/cmd/cancel_goal': S['res'] = 4 if S['res'] in (1, 6) else S['res']; S['vx'] = 0.0
            elif self.path == '/cmd/max_speed': S['max_speed'] = float(body['speed']); print('max_speed ->', S['max_speed'], flush=True)
            elif self.path == '/cmd/speed': S['cmd_vx'] = body.get('vx', 0.0); S['vth'] = body.get('vth', 0.0); S['cmd_t'] = time.time()
            else: return self.send_error(404)
        self._send({'status': 'success'})

S['cmd_vx'] = 0.0
threading.Thread(target=sim, daemon=True).start()
print(f'mock reeman on :{PORT}', flush=True)
ThreadingHTTPServer(('0.0.0.0', PORT), H).serve_forever()
