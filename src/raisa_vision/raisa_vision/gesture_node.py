import json
import threading
import time
import urllib.error
import urllib.request
from typing import Optional

import cv2
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from raisa_vision.gesture_filter import GestureReading, GestureStabilizer, hand_bearing_rad
from raisa_vision.gst_streamer import GstRtpJpegSink, annotate_hand_frame


class GestureNode(Node):
    """Subscribes to the RAISA vision /events NDJSON stream, publishes gestures, and optionally streams annotated video."""

    def __init__(self) -> None:
        super().__init__("gesture_node")
        self._events_url = str(self.declare_parameter("events_url", "http://127.0.0.1:8090/events").value)
        self._health_url = str(self.declare_parameter("health_url", "http://127.0.0.1:8090/health").value)
        self._mode_url = str(self.declare_parameter("mode_url", "http://127.0.0.1:8090/mode").value)
        self._mjpeg_url = str(self.declare_parameter("mjpeg_url", "http://127.0.0.1:8090/mjpeg").value)
        self._ensure_hand = bool(self.declare_parameter("ensure_hand_mode", True).value)
        self._target_rate = int(self.declare_parameter("target_rate", 10).value)
        self._mirrored = bool(self.declare_parameter("mirrored", True).value)
        self._hfov_deg = float(self.declare_parameter("hfov_deg", 70.0).value)
        self._hold_s = float(self.declare_parameter("hold_s", 0.20).value)
        self._gap_s = float(self.declare_parameter("gap_tolerance_s", 0.45).value)
        self._ema = float(self.declare_parameter("ema_alpha", 0.6).value)
        self._max_event_age_s = float(self.declare_parameter("max_event_age_s", 1.0).value)
        publish_hz = max(1.0, float(self.declare_parameter("publish_hz", 10.0).value))

        self._gst_host = str(self.declare_parameter("gst_host", "").value).strip()
        self._gst_port = int(self.declare_parameter("gst_port", 5600).value)
        self._gst_fps = max(1.0, float(self.declare_parameter("gst_fps", 15.0).value))
        self._gst_quality = max(10, min(100, int(self.declare_parameter("gst_jpeg_quality", 70).value)))
        self._gst_mtu = max(500, int(self.declare_parameter("gst_mtu", 1400).value))

        self._pub = self.create_publisher(String, "vision/gesture", 10)
        self._stabilizer = GestureStabilizer(
            hold_s=self._hold_s,
            gap_tolerance_s=self._gap_s,
            ema_alpha=self._ema,
        )

        self._lock = threading.Lock()
        self._latest_present = False
        self._latest_gesture: Optional[str] = None
        self._latest_x = 0.5
        self._latest_y = 0.5
        self._latest_box: Optional[dict] = None
        self._latest_rx = 0.0
        self._latest_reading = GestureReading("", "", False, False, 0.5, 0.5, 0.0)
        self._latest_bearing = 0.0
        self._connected = False
        self._last_logged_stable = ""

        self._stop_evt = threading.Event()
        self._reader_thread = threading.Thread(target=self._stream_loop, daemon=True)
        self._reader_thread.start()

        self._gst_thread: Optional[threading.Thread] = None
        if self._gst_host:
            self._gst_thread = threading.Thread(target=self._gst_loop, daemon=True)
            self._gst_thread.start()

        self._timer = self.create_timer(1.0 / publish_hz, self._on_timer)
        self.get_logger().info(
            f"gesture_node started: events={self._events_url}, hold={self._hold_s:.2f}s, "
            f"gap={self._gap_s:.2f}s, rate={self._target_rate}Hz, hfov={self._hfov_deg:.1f}deg, "
            f"mirrored={self._mirrored}, gst={f'udp://{self._gst_host}:{self._gst_port}' if self._gst_host else 'off'}"
        )

    def _ensure_hand_detection(self) -> None:
        if not self._ensure_hand:
            return
        try:
            with urllib.request.urlopen(self._health_url, timeout=2.0) as resp:
                health = json.loads(resp.read().decode("utf-8"))
            detect = list(health.get("detect") or [])
            cur_rate = int(round(float(health.get("rate", 5))))
            want_rate = max(1, min(15, self._target_rate)) if self._target_rate > 0 else cur_rate
            if "hand" in detect and cur_rate >= want_rate:
                return
            if "hand" not in detect:
                detect.append("hand")
            payload = json.dumps({"detect": detect, "rate": max(cur_rate, want_rate)}).encode("utf-8")
            req = urllib.request.Request(
                self._mode_url,
                data=payload,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=2.0) as resp:
                resp.read()
            self.get_logger().info(
                f"Configured vision service: detect={detect}, rate={max(cur_rate, want_rate)}Hz"
            )
        except Exception as exc:
            self.get_logger().warn(f"Could not verify/enable hand mode via {self._health_url}: {exc}")

    def _stream_loop(self) -> None:
        while not self._stop_evt.is_set():
            try:
                self._ensure_hand_detection()
                with urllib.request.urlopen(self._events_url, timeout=15.0) as resp:
                    if not self._connected:
                        self._connected = True
                        self.get_logger().info(f"Connected to {self._events_url}")
                    for raw_line in resp:
                        if self._stop_evt.is_set():
                            break
                        line = raw_line.decode("utf-8", errors="ignore").strip()
                        if not line:
                            continue
                        try:
                            ev = json.loads(line)
                        except json.JSONDecodeError:
                            continue
                        if ev.get("type") != "hand":
                            continue
                        with self._lock:
                            self._latest_present = bool(ev.get("present", False))
                            self._latest_gesture = ev.get("gesture")
                            self._latest_x = float(ev.get("x", 0.5))
                            self._latest_y = float(ev.get("y", 0.5))
                            box = ev.get("box")
                            self._latest_box = box if isinstance(box, dict) else None
                            self._latest_rx = time.monotonic()
            except Exception as exc:
                if self._connected:
                    self._connected = False
                    self.get_logger().warn(f"Vision stream disconnected ({exc}); reconnecting...")
                time.sleep(1.0)

    def _gst_loop(self) -> None:
        sink: Optional[GstRtpJpegSink] = None
        cap: Optional[cv2.VideoCapture] = None
        try:
            sink = GstRtpJpegSink(
                host=self._gst_host,
                port=self._gst_port,
                fps=self._gst_fps,
                mtu=self._gst_mtu,
            )
            self.get_logger().info(
                f"GStreamer RTP/JPEG streaming to udp://{self._gst_host}:{self._gst_port} "
                f"from {self._mjpeg_url} @{self._gst_fps:.0f}fps"
            )
            period = 1.0 / self._gst_fps
            last_push = 0.0
            while not self._stop_evt.is_set():
                if cap is None or not cap.isOpened():
                    cap = cv2.VideoCapture(self._mjpeg_url)
                    if not cap.isOpened():
                        cap.release()
                        cap = None
                        time.sleep(0.5)
                        continue
                    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

                ok, frame = cap.read()
                if not ok or frame is None:
                    cap.release()
                    cap = None
                    time.sleep(0.2)
                    continue

                now = time.monotonic()
                if now - last_push < period * 0.85:
                    continue
                last_push = now

                with self._lock:
                    reading = self._latest_reading
                    bearing = self._latest_bearing
                    box = dict(self._latest_box) if self._latest_box else None

                vis = annotate_hand_frame(
                    frame_bgr=frame,
                    box=box,
                    x=reading.x,
                    y=reading.y,
                    gesture=reading.gesture,
                    raw_gesture=reading.raw_gesture,
                    stable=reading.stable,
                    hold_s=reading.hold_s,
                    bearing_rad=bearing,
                )
                ok_enc, jpeg = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, self._gst_quality])
                if ok_enc:
                    sink.push_jpeg(jpeg.tobytes())
        except Exception as exc:
            self.get_logger().error(f"GStreamer stream error: {exc}")
        finally:
            if cap is not None:
                cap.release()
            if sink is not None:
                sink.close()

    def _on_timer(self) -> None:
        now = time.monotonic()
        with self._lock:
            stale = (self._latest_rx <= 0.0) or ((now - self._latest_rx) > self._max_event_age_s)
            present = False if stale else self._latest_present
            gesture = None if stale else self._latest_gesture
            x = 0.5 if stale else self._latest_x
            y = 0.5 if stale else self._latest_y

        reading = self._stabilizer.update(present, gesture, x, y, now)
        bearing = hand_bearing_rad(reading.x, self._hfov_deg, self._mirrored) if reading.gesture else 0.0

        with self._lock:
            self._latest_reading = reading
            self._latest_bearing = bearing

        stable_name = reading.gesture if reading.stable else ""
        if stable_name != self._last_logged_stable:
            if stable_name:
                self.get_logger().info(
                    f"Gesture stable: '{stable_name}' (x={reading.x:.2f}, bearing={bearing * 57.2958:+.1f} deg)"
                )
            else:
                self.get_logger().info(f"Gesture cleared (was '{self._last_logged_stable}')")
            self._last_logged_stable = stable_name

        payload = {
            "stamp": self.get_clock().now().nanoseconds * 1e-9,
            "gesture": reading.gesture,
            "raw_gesture": reading.raw_gesture,
            "present": reading.present,
            "stable": reading.stable,
            "x": round(reading.x, 4),
            "y": round(reading.y, 4),
            "bearing_rad": round(bearing, 4),
            "hold_s": round(reading.hold_s, 3),
        }
        msg = String()
        msg.data = json.dumps(payload, separators=(",", ":"))
        self._pub.publish(msg)

    def destroy_node(self) -> bool:
        self._stop_evt.set()
        if self._gst_thread is not None:
            self._gst_thread.join(timeout=2.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GestureNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

