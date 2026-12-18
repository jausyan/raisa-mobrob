from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import threading
from typing import Optional

import cv2
import numpy as np

from raisa_vision.pnp import FacePoseM
from raisa_vision.tracker import FaceBox


def annotate_frame(
    frame_bgr: np.ndarray,
    boxes: list[FaceBox],
    target: Optional[FaceBox],
    pose: Optional[FacePoseM] = None,
) -> np.ndarray:
    """Draw detected face boxes, locked target, and 3D meter pose overlay on an upright frame."""
    vis = frame_bgr.copy()
    h_px, w_px = vis.shape[:2]

    for box in boxes:
        x0 = int(max(0.0, box.cx - box.w * 0.5) * w_px)
        y0 = int(max(0.0, box.cy - box.h * 0.5) * h_px)
        x1 = int(min(1.0, box.cx + box.w * 0.5) * w_px)
        y1 = int(min(1.0, box.cy + box.h * 0.5) * h_px)
        cv2.rectangle(vis, (x0, y0), (x1, y1), (0, 200, 255), 1)

    if target is not None:
        x0 = int(max(0.0, target.cx - target.w * 0.5) * w_px)
        y0 = int(max(0.0, target.cy - target.h * 0.5) * h_px)
        x1 = int(min(1.0, target.cx + target.w * 0.5) * w_px)
        y1 = int(min(1.0, target.cy + target.h * 0.5) * h_px)
        cv2.rectangle(vis, (x0, y0), (x1, y1), (0, 255, 0), 2)
        if pose is not None and pose.landmarks_px:
            for u, v in pose.landmarks_px:
                cv2.circle(vis, (u, v), 3, (255, 255, 0), -1)
        else:
            cv2.circle(vis, (int(target.cx * w_px), int(target.cy * h_px)), 4, (0, 255, 0), -1)

        if pose is not None:
            label = f'X:{pose.x_m:+.2f} Y:{pose.y_m:+.2f} Z:{pose.z_m:.2f}m [{pose.method}]'
            hud_text = f'LOCKED Z={pose.z_m:.2f}m (faces: {len(boxes)})'
        else:
            err_x = (0.5 - target.cx) * 2.0
            label = f'LOCKED w={target.w:.2f} err={err_x:+.2f}'
            hud_text = f'LOCKED (faces: {len(boxes)})'
        cv2.putText(
            vis,
            label,
            (x0, max(22, y0 - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 255, 0),
            2,
        )
        hud_color = (0, 255, 0)
    else:
        hud_text = 'NO FACE'
        hud_color = (0, 140, 255)

    cv2.putText(vis, hud_text, (16, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.8, hud_color, 2)
    return vis


def annotate_hand_frame(
    frame_bgr: np.ndarray,
    box: Optional[dict],
    x: float,
    y: float,
    gesture: str,
    raw_gesture: str,
    stable: bool,
    hold_s: float,
    bearing_rad: float,
) -> np.ndarray:
    """Draw detected hand box, (x, y) point, bearing, and gesture status HUD on a frame."""
    vis = frame_bgr.copy()
    h_px, w_px = vis.shape[:2]

    # Center reference line
    cv2.line(vis, (w_px // 2, 0), (w_px // 2, h_px), (90, 90, 90), 1)

    if gesture:
        color = (0, 255, 0) if stable else (0, 220, 255)
        if isinstance(box, dict) and box.get('w', 0.0) > 0.0 and box.get('h', 0.0) > 0.0:
            x0 = int(max(0.0, float(box.get('x', 0.0))) * w_px)
            y0 = int(max(0.0, float(box.get('y', 0.0))) * h_px)
            x1 = int(min(1.0, float(box.get('x', 0.0)) + float(box.get('w', 0.0))) * w_px)
            y1 = int(min(1.0, float(box.get('y', 0.0)) + float(box.get('h', 0.0))) * h_px)
            cv2.rectangle(vis, (x0, y0), (x1, y1), color, 2)
        cx_px = int(max(0.0, min(1.0, x)) * w_px)
        cy_px = int(max(0.0, min(1.0, y)) * h_px)
        cv2.circle(vis, (cx_px, cy_px), 6, color, -1)
        brg_deg = math.degrees(bearing_rad)
        tag = f'STABLE {hold_s:.1f}s' if stable else f'HOLD {hold_s:.1f}s'
        hud_text = f'GESTURE: {gesture} [{tag}] brg={brg_deg:+.1f}deg'
        pos_text = f'x={x:.2f} y={y:.2f} raw={raw_gesture or "-"}'
    else:
        color = (0, 140, 255)
        hud_text = 'NO HAND'
        pos_text = 'x=0.50 y=0.50'

    cv2.putText(vis, hud_text, (16, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.75, color, 2)
    cv2.putText(vis, pos_text, (16, h_px - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
    return vis


class GstRtpJpegSink:
    """Streams JPEG frames over UDP as RTP/JPEG matching script/gst_host.sh."""

    def __init__(self, host: str, port: int = 5600, fps: float = 15.0, mtu: int = 1400) -> None:
        import gi

        gi.require_version('Gst', '1.0')
        from gi.repository import Gst

        Gst.init(None)
        self._Gst = Gst
        rate = max(1, int(round(fps)))
        desc = (
            f'appsrc name=src is-live=true format=time do-timestamp=true '
            f'caps="image/jpeg,framerate={rate}/1" ! jpegparse ! rtpjpegpay mtu={int(mtu)} ! '
            f'udpsink host={host} port={int(port)} sync=false'
        )
        self._pipe = Gst.parse_launch(desc)
        self._src = self._pipe.get_by_name('src')
        self._pipe.set_state(Gst.State.PLAYING)

    def push_jpeg(self, jpeg_bytes: bytes) -> None:
        buf = self._Gst.Buffer.new_wrapped(jpeg_bytes)
        self._src.emit('push-buffer', buf)

    def close(self) -> None:
        try:
            if self._src is not None:
                self._src.emit('end-of-stream')
        except Exception:
            pass
        self._pipe.set_state(self._Gst.State.NULL)


class _ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class LocalMjpegServer:
    """Serves annotated MJPEG on localhost for SSH-tunneled browser preview."""

    def __init__(self, port: int = 8091) -> None:
        self._cond = threading.Condition()
        self._latest_jpeg: Optional[bytes] = None
        self._frame_id = 0
        self._clients = 0
        self._closed = False
        parent = self

        class _Handler(BaseHTTPRequestHandler):
            protocol_version = 'HTTP/1.1'

            def do_GET(self) -> None:  # noqa: N802
                if self.path == '/health':
                    body = json.dumps({'status': 'ok'}).encode()
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/json')
                    self.send_header('Content-Length', str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return

                if self.path != '/mjpeg':
                    self.send_error(404)
                    return

                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()

                with parent._cond:
                    parent._clients += 1
                last_sent = -1
                try:
                    while True:
                        with parent._cond:
                            while (
                                not parent._closed
                                and parent._frame_id == last_sent
                            ):
                                parent._cond.wait(timeout=1.0)
                            if parent._closed:
                                break
                            if parent._frame_id == last_sent or parent._latest_jpeg is None:
                                continue
                            data = parent._latest_jpeg
                            last_sent = parent._frame_id
                        header = (
                            b'--frame\r\nContent-Type: image/jpeg\r\n'
                            + f'Content-Length: {len(data)}\r\n\r\n'.encode()
                        )
                        self.wfile.write(header + data + b'\r\n')
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    with parent._cond:
                        parent._clients = max(0, parent._clients - 1)

            def log_message(self, *args) -> None:
                pass

        self._server = _ReusableThreadingHTTPServer(('127.0.0.1', int(port)), _Handler)
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()

    @property
    def has_clients(self) -> bool:
        with self._cond:
            return self._clients > 0

    def push_jpeg(self, jpeg_bytes: bytes) -> None:
        with self._cond:
            self._latest_jpeg = jpeg_bytes
            self._frame_id += 1
            self._cond.notify_all()

    def close(self) -> None:
        with self._cond:
            self._closed = True
            self._cond.notify_all()
        self._server.shutdown()
        self._server.server_close()

