"""Waypoints chosen in the web panel, kept in one JSON file (map frame of the Reeman base: metres, yaw in radians)."""
import json
import math
import os
import re
import tempfile
import threading

_NAME = re.compile(r'^[\w][\w .\-]{0,39}$')
LIMIT = 1000.0


class WaypointError(ValueError):
    pass


def clean_waypoint(name, x, y, yaw):
    if not isinstance(name, str) or not _NAME.match(name.strip()):
        raise WaypointError('name must be 1-40 letters, digits, space, dot, dash or underscore')
    vals = []
    for label, v in (('x', x), ('y', y), ('yaw', yaw)):
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or abs(v) > LIMIT:
            raise WaypointError('%s must be a finite number' % label)
        vals.append(float(v))
    # wrap the heading to (-pi, pi]
    vals[2] = math.atan2(math.sin(vals[2]), math.cos(vals[2]))
    return {'name': name.strip(), 'x': round(vals[0], 3), 'y': round(vals[1], 3), 'yaw': round(vals[2], 4)}


class WaypointStore:
    def __init__(self, path):
        self.path = path
        self._lock = threading.Lock()
        self._items = {}
        self._load()

    def _load(self):
        try:
            with open(self.path) as f:
                for w in json.load(f).get('waypoints', []):
                    c = clean_waypoint(w.get('name'), w.get('x'), w.get('y'), w.get('yaw'))
                    self._items[c['name']] = c
        except FileNotFoundError:
            pass
        except (ValueError, OSError, AttributeError):
            # a corrupt file must not stop the panel: keep it aside and start empty
            try:
                os.replace(self.path, self.path + '.corrupt')
            except OSError:
                pass

    def _save(self):
        d = os.path.dirname(self.path) or '.'
        os.makedirs(d, exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=d, prefix='.wp-', suffix='.tmp')
        try:
            with os.fdopen(fd, 'w') as f:
                json.dump({'waypoints': list(self._items.values())}, f, indent=1)
            os.replace(tmp, self.path)
        finally:
            if os.path.exists(tmp):
                os.unlink(tmp)

    def list(self):
        with self._lock:
            return sorted(self._items.values(), key=lambda w: w['name'].lower())

    def get(self, name):
        with self._lock:
            return self._items.get(name)

    def upsert(self, name, x, y, yaw):
        w = clean_waypoint(name, x, y, yaw)
        with self._lock:
            self._items[w['name']] = w
            self._save()
        return w

    def delete(self, name):
        with self._lock:
            if name not in self._items:
                return False
            del self._items[name]
            self._save()
            return True
