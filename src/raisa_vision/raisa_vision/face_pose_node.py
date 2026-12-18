import threading
import time
from typing import Optional, Union

import cv2
from geometry_msgs.msg import Twist
import mediapipe as mp
import numpy as np
import rclpy
from rclpy.node import Node

from raisa_vision.gst_streamer import GstRtpJpegSink, LocalMjpegServer, annotate_frame
from raisa_vision.pnp import (
    DEFAULT_CALIB_PATH,
    LANDMARK_IDS,
    CameraIntrinsics,
    FacePoseM,
    estimate_pinhole_m,
    load_calibration_yaml,
    smooth_pose,
    solve_face_pnp,
)
from raisa_vision.tracker import FaceBox, FaceLockTracker


def _parse_source(src: str) -> Union[int, str]:
    s = str(src).strip()
    if s.isdigit():
        return int(s)
    return s


def _clamp01(val: float) -> float:
    return max(0.0, min(1.0, float(val)))


class _LatestFrameReader:
    """Continuously drains VideoCapture on a background thread to avoid MJPEG lag."""

    def __init__(self, source: Union[int, str]) -> None:
        self._source = source
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._frame = None
        self._frame_id = 0
        self._frame_ts = 0.0
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        cap: Optional[cv2.VideoCapture] = None
        while not self._stop.is_set():
            if cap is None or not cap.isOpened():
                cap = cv2.VideoCapture(self._source)
                if not cap.isOpened():
                    cap.release()
                    cap = None
                    time.sleep(0.5)
                    continue
            ok, frame = cap.read()
            if not ok or frame is None:
                cap.release()
                cap = None
                time.sleep(0.5)
                continue
            with self._lock:
                self._frame = frame
                self._frame_id += 1
                self._frame_ts = time.monotonic()
        if cap is not None:
            cap.release()

    def latest(self) -> tuple[Optional[object], int, float]:
        with self._lock:
            return self._frame, self._frame_id, self._frame_ts

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)


class FacePoseNode(Node):
    """Detects faces, locks onto the closest target, solves 3D meter pose via solvePnP, and publishes Twist."""

    def __init__(self) -> None:
        super().__init__('face_pose_node')

        self.topic_name = str(self.declare_parameter('topic_name', '/face_pose').value)
        video_source = str(
            self.declare_parameter('video_source', 'http://127.0.0.1:8090/mjpeg').value
        )
        self.source_is_mirrored = bool(self.declare_parameter('source_is_mirrored', True).value)
        publish_hz = max(1.0, float(self.declare_parameter('publish_hz', 15.0).value))
        min_conf = float(self.declare_parameter('min_confidence', 0.55).value)
        model_sel = int(self.declare_parameter('model_selection', 1).value)
        lock_hold_sec = float(self.declare_parameter('lock_hold_sec', 0.8).value)
        self.hfov_deg = float(self.declare_parameter('hfov_deg', 70.4).value)
        self.face_width_m = float(self.declare_parameter('face_width_m', 0.15).value)
        self.pnp_ema_alpha = float(self.declare_parameter('pnp_ema_alpha', 0.5).value)
        calib_file = str(self.declare_parameter('calib_file', DEFAULT_CALIB_PATH).value).strip()
        self._calib: Optional[CameraIntrinsics] = load_calibration_yaml(calib_file) if calib_file else None
        gst_host = str(self.declare_parameter('gst_host', '').value).strip()
        gst_port = int(self.declare_parameter('gst_port', 5600).value)
        self.jpeg_quality = max(10, min(100, int(self.declare_parameter('jpeg_quality', 80).value)))
        mjpeg_port = int(self.declare_parameter('mjpeg_port', 8091).value)

        self._pub = self.create_publisher(Twist, self.topic_name, 10)
        self._tracker = FaceLockTracker(lock_hold_sec=lock_hold_sec)
        self._detector = mp.solutions.face_detection.FaceDetection(
            model_selection=model_sel,
            min_detection_confidence=min_conf,
        )
        self._face_mesh = mp.solutions.face_mesh.FaceMesh(
            static_image_mode=True,
            max_num_faces=1,
            refine_landmarks=False,
            min_detection_confidence=0.5,
        )
        self._reader = _LatestFrameReader(_parse_source(video_source))
        self._gst_sink: Optional[GstRtpJpegSink] = None
        if gst_host:
            try:
                self._gst_sink = GstRtpJpegSink(gst_host, gst_port, publish_hz)
                self.get_logger().info(f'Forwarding annotated RTP/JPEG stream to udp://{gst_host}:{gst_port}')
            except Exception as exc:
                self.get_logger().warn(f'Failed to start GStreamer sink ({gst_host}:{gst_port}): {exc}')

        self._mjpeg_srv: Optional[LocalMjpegServer] = None
        if mjpeg_port > 0:
            try:
                self._mjpeg_srv = LocalMjpegServer(mjpeg_port)
                self.get_logger().info(f'Annotated MJPEG preview at http://127.0.0.1:{mjpeg_port}/mjpeg')
            except Exception as exc:
                self.get_logger().warn(f'Failed to start local MJPEG server on :{mjpeg_port}: {exc}')

        self._last_frame_id = -1
        self._prev_pose: Optional[FacePoseM] = None
        self._last_detected: Optional[bool] = None
        self._last_log_ts = 0.0

        self._timer = self.create_timer(1.0 / publish_hz, self._on_timer)
        if self._calib is not None:
            calib_msg = (
                f'calibrated ({self._calib.width}x{self._calib.height}, '
                f'rms={self._calib.reproj_error_px:.2f}px)'
            )
        else:
            calib_msg = f'nominal hfov={self.hfov_deg:.1f}deg (no calib YAML)'
        self.get_logger().info(
            f'Publishing 3D face pose (m) Twist on {self.topic_name} from {video_source} '
            f'(mirrored={self.source_is_mirrored}, {calib_msg})'
        )

    def _estimate_pose_m(
        self, rgb_upright: np.ndarray, target: FaceBox, w_px: int, h_px: int
    ) -> FacePoseM:
        # Run FaceMesh on a padded ROI crop around the locked face so distant faces (>2m) still resolve.
        pad_w = target.w * 0.4
        pad_h = target.h * 0.4
        x0 = max(0, int((target.cx - target.w * 0.5 - pad_w) * w_px))
        y0 = max(0, int((target.cy - target.h * 0.5 - pad_h) * h_px))
        x1 = min(w_px, int((target.cx + target.w * 0.5 + pad_w) * w_px))
        y1 = min(h_px, int((target.cy + target.h * 0.5 + pad_h) * h_px))

        if (x1 - x0) >= 24 and (y1 - y0) >= 24:
            crop = rgb_upright[y0:y1, x0:x1]
            mesh_res = self._face_mesh.process(crop)
            if mesh_res.multi_face_landmarks:
                lms = mesh_res.multi_face_landmarks[0].landmark
                cw = float(x1 - x0)
                ch = float(y1 - y0)
                pts_2d = np.array(
                    [[x0 + lms[idx].x * cw, y0 + lms[idx].y * ch] for idx in LANDMARK_IDS],
                    dtype=np.float64,
                )
                pose = solve_face_pnp(pts_2d, w_px, h_px, self.hfov_deg, self._calib)
                if pose is not None:
                    return pose

        return estimate_pinhole_m(target, w_px, h_px, self.hfov_deg, self.face_width_m, self._calib)

    def _on_timer(self) -> None:
        now = time.monotonic()
        frame, frame_id, frame_ts = self._reader.latest()

        if frame is None or (now - frame_ts) > 1.0:
            self._prev_pose = None
            self._publish_twist(None, now)
            return

        if frame_id == self._last_frame_id:
            return
        self._last_frame_id = frame_id

        upright = cv2.flip(frame, 1) if self.source_is_mirrored else frame
        h_px, w_px = upright.shape[:2]
        rgb = cv2.cvtColor(upright, cv2.COLOR_BGR2RGB)
        res = self._detector.process(rgb)

        boxes: list[FaceBox] = []
        if res.detections:
            for det in res.detections:
                rb = det.location_data.relative_bounding_box
                x0 = _clamp01(rb.xmin)
                y0 = _clamp01(rb.ymin)
                x1 = _clamp01(rb.xmin + rb.width)
                y1 = _clamp01(rb.ymin + rb.height)
                bw = x1 - x0
                bh = y1 - y0
                if bw <= 0.0 or bh <= 0.0:
                    continue
                boxes.append(FaceBox(cx=x0 + bw * 0.5, cy=y0 + bh * 0.5, w=bw, h=bh))

        target = self._tracker.update(boxes, now)
        pose: Optional[FacePoseM] = None
        if target is not None:
            raw_pose = self._estimate_pose_m(rgb, target, w_px, h_px)
            pose = smooth_pose(self._prev_pose, raw_pose, self.pnp_ema_alpha)
            self._prev_pose = pose
        else:
            self._prev_pose = None

        self._publish_twist(pose, now)

        need_mjpeg = self._mjpeg_srv is not None and self._mjpeg_srv.has_clients
        if self._gst_sink is not None or need_mjpeg:
            vis = annotate_frame(upright, boxes, target, pose)
            ok, jpg = cv2.imencode('.jpg', vis, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
            if ok:
                data = jpg.tobytes()
                if self._gst_sink is not None:
                    self._gst_sink.push_jpeg(data)
                if need_mjpeg:
                    self._mjpeg_srv.push_jpeg(data)

    def _publish_twist(self, pose: Optional[FacePoseM], now: float) -> None:
        msg = Twist()
        detected = pose is not None
        if pose is not None:
            msg.linear.x = float(pose.x_m)
            msg.linear.y = float(pose.y_m)
            msg.linear.z = float(pose.z_m)
            msg.angular.x = float(pose.pitch_deg)
            msg.angular.y = float(pose.yaw_deg)
            msg.angular.z = float(pose.bearing_deg)

        self._pub.publish(msg)

        if detected != self._last_detected or (detected and now - self._last_log_ts >= 2.0):
            self._last_detected = detected
            self._last_log_ts = now
            if pose is not None:
                self.get_logger().info(
                    f'Locked face [{pose.method}]: X={pose.x_m:+.2f}m, Y={pose.y_m:+.2f}m, '
                    f'Z={pose.z_m:.2f}m, bearing={pose.bearing_deg:+.1f}deg'
                )
            else:
                self.get_logger().info('No face detected (publishing zeros)')

    def destroy_node(self) -> bool:
        try:
            self._pub.publish(Twist())
        except Exception:
            pass
        if self._gst_sink is not None:
            self._gst_sink.close()
        if self._mjpeg_srv is not None:
            self._mjpeg_srv.close()
        self._reader.stop()
        self._detector.close()
        self._face_mesh.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FacePoseNode()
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
