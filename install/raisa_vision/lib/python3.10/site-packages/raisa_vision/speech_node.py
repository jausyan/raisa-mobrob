from dataclasses import dataclass
import json
import os
import subprocess
import threading
import time
import urllib.request
from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

DEFAULT_GREETING_WAV = '/opt/raisa/audio/halo-saya-raisa.wav'
DEFAULT_PASSING_WAV = '/opt/raisa/audio/permisi-saya-mau-lewat.wav'


@dataclass(frozen=True)
class ClipSpec:
    kind: str
    path: str
    emotion: str
    duration_ms: int


def resolve_clip(
    text: str,
    greeting_audio: str = DEFAULT_GREETING_WAV,
    passing_audio: str = DEFAULT_PASSING_WAV,
) -> Optional[ClipSpec]:
    """Map a /mission/say message to an existing local audio clip and kiosk emotion."""
    raw = str(text or '').strip()
    if not raw:
        return None

    # Allow passing an explicit local audio file path directly.
    if raw.startswith('/') and os.path.isfile(raw):
        return ClipSpec(kind='custom', path=raw, emotion='happy', duration_ms=3200)

    low = raw.lower()
    if any(k in low for k in ('permisi', 'lewat', 'passing')):
        return ClipSpec(kind='passing', path=passing_audio, emotion='surprised', duration_ms=3200)
    if any(k in low for k in ('halo', 'hello', 'greeting', 'sapa', 'bantu', 'senang', 'raisa')):
        return ClipSpec(kind='greeting', path=greeting_audio, emotion='happy', duration_ms=3200)
    return None


class PlaybackGate:
    """Prevents overlapping playback and suppresses repeated triggers within cooldown_s."""

    def __init__(self, cooldown_s: float = 5.0) -> None:
        self._cooldown_s = max(0.0, float(cooldown_s))
        self._lock = threading.Lock()
        self._playing = False
        self._last_played: dict[str, float] = {}

    def try_acquire(self, kind: str, now: float) -> bool:
        with self._lock:
            if self._playing:
                return False
            last = self._last_played.get(kind, -1e9)
            if (now - last) < self._cooldown_s:
                return False
            self._playing = True
            self._last_played[kind] = now
            return True

    def release(self) -> None:
        with self._lock:
            self._playing = False


def _audio_env() -> dict[str, str]:
    env = os.environ.copy()
    if not env.get('XDG_RUNTIME_DIR'):
        env['XDG_RUNTIME_DIR'] = f'/run/user/{os.getuid()}'
    return env


def _post_emotion(kiosk_url: str, emotion: str, duration_ms: int) -> None:
    if not kiosk_url:
        return
    try:
        payload = json.dumps({'emotion': emotion, 'durationMs': int(duration_ms)}).encode('utf-8')
        req = urllib.request.Request(
            kiosk_url,
            data=payload,
            headers={'Content-Type': 'application/json'},
            method='POST',
        )
        with urllib.request.urlopen(req, timeout=0.5) as resp:
            resp.read()
    except Exception:
        pass


class SpeechNode(Node):
    """Plays local RAISA voice clips when /mission/say receives matching phrases."""

    def __init__(self) -> None:
        super().__init__('speech_node')
        topic = str(self.declare_parameter('say_topic', 'mission/say').value)
        self._greeting_audio = str(
            self.declare_parameter('greeting_audio', DEFAULT_GREETING_WAV).value
        )
        self._passing_audio = str(
            self.declare_parameter('passing_audio', DEFAULT_PASSING_WAV).value
        )
        self._kiosk_emotion_url = str(
            self.declare_parameter('kiosk_emotion_url', 'http://127.0.0.1:8080/api/emotion').value
        ).strip()
        cooldown_s = float(self.declare_parameter('cooldown_s', 5.0).value)
        self._dry_run = bool(self.declare_parameter('dry_run', False).value)

        self._gate = PlaybackGate(cooldown_s=cooldown_s)
        self._sub = self.create_subscription(String, topic, self._on_say, 10)

        for kind, path in (('greeting', self._greeting_audio), ('passing', self._passing_audio)):
            if not os.path.isfile(path):
                self.get_logger().warn(f'Audio clip not found ({kind}): {path}')

        self.get_logger().info(
            f'speech_node listening on {topic} '
            f'(greeting={self._greeting_audio}, passing={self._passing_audio}, '
            f'cooldown={cooldown_s:.1f}s, dry_run={self._dry_run})'
        )

    def _on_say(self, msg: String) -> None:
        clip = resolve_clip(msg.data, self._greeting_audio, self._passing_audio)
        if clip is None:
            self.get_logger().warn(f"Unmapped /mission/say text (no local clip): '{msg.data}'")
            return
        if not os.path.isfile(clip.path):
            self.get_logger().warn(f'Cannot play {clip.kind}: missing file {clip.path}')
            return
        if not self._gate.try_acquire(clip.kind, time.monotonic()):
            self.get_logger().info(f'Skipped {clip.kind} (busy or in cooldown)')
            return

        threading.Thread(target=self._play_worker, args=(clip,), daemon=True).start()

    def _play_worker(self, clip: ClipSpec) -> None:
        try:
            if self._dry_run:
                self.get_logger().info(f'[dry_run] Would play {clip.kind}: {clip.path}')
                return

            self.get_logger().info(f'Playing {clip.kind}: {clip.path}')
            _post_emotion(self._kiosk_emotion_url, clip.emotion, clip.duration_ms)
            env = _audio_env()
            res = subprocess.run(
                ['paplay', clip.path],
                env=env,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
                text=True,
                timeout=15.0,
            )
            if res.returncode != 0:
                self.get_logger().warn(
                    f'paplay failed (rc={res.returncode}: {res.stderr.strip()}); trying aplay'
                )
                subprocess.run(
                    ['aplay', '-q', clip.path],
                    env=env,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    timeout=15.0,
                )
        except Exception as exc:
            self.get_logger().warn(f'Audio playback error ({clip.kind}): {exc}')
        finally:
            self._gate.release()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SpeechNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
