"""The third kiosk window: our own Chrome window with its own profile, open only while a mission runs.
Only the process this class started is ever closed (its own session / process group)."""
import os
import shlex
import signal
import subprocess
import time

DEFAULT_COMMAND = ('google-chrome-stable --kiosk --user-data-dir=/tmp/raisa-kiosk-ui --window-position=0,768 '
                   '--window-size=1200x1920 --autoplay-policy=no-user-gesture-required --disable-infobars --no-first-run '
                   '--noerrdialogs --disable-session-crashed-bubble --disable-features=Translate,OutdatedBuildDetector '
                   '--password-store=basic --touch-events=enabled --disable-pinch --overscroll-history-navigation=0 {url}')
# --password-store=basic: a fresh profile otherwise makes Chrome ask to unlock / create the gnome keyring (a password pop-up on the screen).
# The other kiosk windows of the robot use the same flag.


class KioskWindow:
    def __init__(self, command=DEFAULT_COMMAND, spawn=None, killpg=None, display=':0', xauthority=None, clock=time.monotonic):
        self.command = command
        self._spawn = spawn or subprocess.Popen
        self._killpg = killpg or os.killpg
        self.display = display
        self.xauthority = xauthority or os.path.expanduser('~/.Xauthority')
        self._clock = clock
        self._proc = None

    def alive(self):
        return self._proc is not None and self._proc.poll() is None

    def build(self, url):
        argv = shlex.split(self.command.replace('{url}', url))
        if '{url}' not in self.command:
            argv.append(url)
        return argv

    def open(self, url):
        if self.alive():
            return False
        env = dict(os.environ)
        env.setdefault('DISPLAY', self.display)
        env.setdefault('XAUTHORITY', self.xauthority)
        self._proc = self._spawn(self.build(url), env=env, start_new_session=True,
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, stdin=subprocess.DEVNULL)
        return True

    def close(self, grace=3.0):
        p = self._proc
        if p is None:
            return False
        self._proc = None
        if p.poll() is not None:
            return False
        try:
            self._killpg(p.pid, signal.SIGTERM)
        except (ProcessLookupError, PermissionError):
            return True
        t0 = self._clock()
        while p.poll() is None and self._clock() - t0 < grace:
            time.sleep(0.05)
        if p.poll() is None:
            try:
                self._killpg(p.pid, signal.SIGKILL)
            except (ProcessLookupError, PermissionError):
                pass
        return True
