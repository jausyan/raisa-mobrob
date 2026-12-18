"""ROS 2 Camera + LiDAR fusion node for detecting a person in front of RAISA.

Subscribes:
  - Camera stream (url MJPEG / device / sensor_msgs/Image)
  - reeman/laser_points (sensor_msgs/PointCloud2)
  - reeman/pose         (geometry_msgs/PoseStamped)

Publishes:
  - person_front/detected    (std_msgs/Bool)
  - person_front/state       (std_msgs/String, JSON)
  - person_front/pose        (geometry_msgs/PoseStamped, base_link)
  - person_front/markers     (visualization_msgs/MarkerArray, map)
  - person_front/debug_image (sensor_msgs/CompressedImage, rendered only when subscribed)
"""
import json
import math
import struct
import threading
import time
from typing import List, Optional, Tuple, Union

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

from vision_person.detector import CameraHandDetector, CameraPersonDetector, HandDetection
from vision_person.fusion import (
    CameraIntrinsics,
    DetectionHysteresis,
    FusionOutcome,
    FusionParams,
    LidarPoint,
    bearing_to_pixel,
    filter_front_points,
    fuse_detections,
    map_to_robot,
)


def _yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _unpack_pointcloud2_xy(msg: Image) -> List[Tuple[float, float]]:
    """Extract (x, y) floats from PointCloud2 without external helper dependencies."""
    n_pts = int(msg.width) * int(msg.height)
    if n_pts <= 0 or msg.point_step < 8 or not msg.data:
        return []
    off_x = None
    off_y = None
    for f in msg.fields:
        if f.name == "x":
            off_x = int(f.offset)
        elif f.name == "y":
            off_y = int(f.offset)
    if off_x is None or off_y is None:
        return []
    endian = ">" if msg.is_bigendian else "<"
    step = int(msg.point_step)
    buf = memoryview(msg.data)
    limit = min(len(buf), n_pts * step)
    pts: List[Tuple[float, float]] = []
    for base in range(0, limit - step + 1, step):
        x = struct.unpack_from(endian + "f", buf, base + off_x)[0]
        y = struct.unpack_from(endian + "f", buf, base + off_y)[0]
        if math.isfinite(x) and math.isfinite(y):
            pts.append((float(x), float(y)))
    return pts


def _image_msg_to_bgr(msg: Image) -> Optional[np.ndarray]:
    if not msg.data or msg.width <= 0 or msg.height <= 0:
        return None
    enc = (msg.encoding or "bgr8").lower()
    arr = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ("bgr8", "rgb8"):
        img = arr.reshape((msg.height, msg.width, 3))
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == "rgb8" else img.copy()
    if enc == "mono8":
        return cv2.cvtColor(arr.reshape((msg.height, msg.width)), cv2.COLOR_GRAY2BGR)
    return None


class _FrameGrabber:
    """Background OpenCV capture draining frames so MJPEG/V4L2 never lags."""

    def __init__(self, source: Union[int, str]):
        self._source = source
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._frame: Optional[np.ndarray] = None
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

    def latest(self) -> Tuple[Optional[np.ndarray], int, float]:
        with self._lock:
            return self._frame, self._frame_id, self._frame_ts

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.5)


class PersonFusionNode(Node):
    def __init__(self):
        super().__init__("person_fusion_node")

        self.input_mode = str(self.declare_parameter("input_mode", "url").value).lower()
        self.input_source = str(self.declare_parameter("input_source", "http://127.0.0.1:8090/mjpeg").value)
        image_topic = str(self.declare_parameter("image_topic", "camera/image_raw").value)
        self.mirrored = bool(self.declare_parameter("mirrored", True).value)
        process_hz = max(1.0, float(self.declare_parameter("process_hz", 8.0).value))
        self.max_frame_age_s = float(self.declare_parameter("max_frame_age_s", 1.0).value)
        detect_width = int(self.declare_parameter("detect_width", 480).value)

        self.intrinsics = CameraIntrinsics(
            calib_width=int(self.declare_parameter("calib_width", 960).value),
            calib_height=int(self.declare_parameter("calib_height", 540).value),
            fx=float(self.declare_parameter("fx", 712.9663024127308).value),
            cx=float(self.declare_parameter("cx", 499.3825459463081).value),
            camera_offset_x_m=float(self.declare_parameter("camera_offset_x_m", 0.0).value),
            camera_offset_y_m=float(self.declare_parameter("camera_offset_y_m", 0.0).value),
            camera_yaw_offset_deg=float(self.declare_parameter("camera_yaw_offset_deg", 0.0).value),
        )

        laser_topic = str(self.declare_parameter("laser_topic", "reeman/laser_points").value)
        pose_topic = str(self.declare_parameter("pose_topic", "reeman/pose").value)
        self.max_laser_age_s = float(self.declare_parameter("max_laser_age_s", 1.0).value)
        self.max_pose_age_s = float(self.declare_parameter("max_pose_age_s", 2.0).value)

        self.params = FusionParams(
            front_cone_deg=float(self.declare_parameter("front_cone_deg", 35.0).value),
            min_range_m=float(self.declare_parameter("min_range_m", 0.25).value),
            max_range_m=float(self.declare_parameter("max_range_m", 4.0).value),
            cluster_radius_m=float(self.declare_parameter("cluster_radius_m", 0.18).value),
            min_cluster_points=int(self.declare_parameter("min_cluster_points", 2).value),
            max_cluster_width_m=float(self.declare_parameter("max_cluster_width_m", 1.10).value),
            bearing_pad_deg=float(self.declare_parameter("bearing_pad_deg", 6.0).value),
            min_camera_conf=float(self.declare_parameter("min_camera_conf", 0.55).value),
            require_both=bool(self.declare_parameter("require_both", True).value),
        )
        face_expand_ratio = float(self.declare_parameter("face_expand_ratio", 2.4).value)
        confirm_frames = int(self.declare_parameter("confirm_frames", 2).value)
        hold_s = float(self.declare_parameter("hold_s", 0.45).value)
        enable_pose = bool(self.declare_parameter("enable_pose", True).value)
        enable_face = bool(self.declare_parameter("enable_face", True).value)
        enable_hand_debug = bool(self.declare_parameter("enable_hand_debug", True).value)
        hand_model_path = str(self.declare_parameter("hand_model_path", "/home/raisa/raisa-mobrob/models/hand_model.npz").value)
        hand_mirror = bool(self.declare_parameter("hand_mirror", True).value)
        self.hand_min_conf = float(self.declare_parameter("hand_min_conf", 0.70).value)

        self.detector = CameraPersonDetector(
            enable_pose=enable_pose,
            enable_face=enable_face,
            detect_width=detect_width,
            min_conf=self.params.min_camera_conf,
            face_expand_ratio=face_expand_ratio,
        )
        self.hand_detector: Optional[CameraHandDetector] = None
        if enable_hand_debug:
            try:
                self.hand_detector = CameraHandDetector(
                    model_path=hand_model_path,
                    detect_width=detect_width,
                    mirror=hand_mirror,
                )
            except Exception as exc:
                self.get_logger().warning("hand debug overlay disabled: %s" % exc)
        self.hysteresis = DetectionHysteresis(confirm_frames=confirm_frames, hold_s=hold_s)

        self._data_lock = threading.Lock()
        self._laser_pts: List[Tuple[float, float]] = []
        self._laser_frame = "map"
        self._laser_ts = 0.0
        self._pose: Optional[Tuple[float, float, float]] = None
        self._pose_ts = 0.0
        self._topic_frame: Optional[np.ndarray] = None
        self._topic_frame_id = 0
        self._topic_frame_ts = 0.0
        self._last_processed_id = -1
        self._last_detected: Optional[bool] = None
        self._help_hand: Optional[dict] = None
        self._help_hand_ts = 0.0

        self._grabber: Optional[_FrameGrabber] = None
        if self.input_mode == "topic":
            self.create_subscription(Image, image_topic, self._on_image, qos_profile_sensor_data)
        else:
            src: Union[int, str] = int(self.input_source) if self.input_source.isdigit() else self.input_source
            self._grabber = _FrameGrabber(src)

        self.create_subscription(PointCloud2_msg := self._pointcloud_type(), laser_topic, self._on_laser, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, pose_topic, self._on_pose, 10)
        self.create_subscription(String, "vision_face/hand", self._on_help_hand, 10)

        self.detected_pub = self.create_publisher(Bool, "person_front/detected", 10)
        self.state_pub = self.create_publisher(String, "person_front/state", 10)
        self.pose_pub = self.create_publisher(PoseStamped, "person_front/pose", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "person_front/markers", 10)
        self.debug_pub = self.create_publisher(CompressedImage, "person_front/debug_image", qos_profile_sensor_data)

        self.timer = self.create_timer(1.0 / process_hz, self._tick)
        self.get_logger().info(
            "person_fusion_node: mode=%s source=%s mirrored=%s laser=%s pose=%s cone=+-%.1f deg range=[%.2f, %.2f]m require_both=%s"
            % (
                self.input_mode,
                image_topic if self.input_mode == "topic" else self.input_source,
                self.mirrored,
                laser_topic,
                pose_topic,
                self.params.front_cone_deg,
                self.params.min_range_m,
                self.params.max_range_m,
                self.params.require_both,
            )
        )

    @staticmethod
    def _pointcloud_type():
        from sensor_msgs.msg import PointCloud2
        return PointCloud2

    def _on_image(self, msg: Image) -> None:
        img = _image_msg_to_bgr(msg)
        if img is None:
            return
        with self._data_lock:
            self._topic_frame = img
            self._topic_frame_id += 1
            self._topic_frame_ts = time.monotonic()

    def _on_laser(self, msg) -> None:
        pts = _unpack_pointcloud2_xy(msg)
        with self._data_lock:
            self._laser_pts = pts
            self._laser_frame = msg.header.frame_id or "map"
            self._laser_ts = time.monotonic()

    def _on_help_hand(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(data, dict):
            with self._data_lock:
                self._help_hand = data
                self._help_hand_ts = time.monotonic()

    def _on_pose(self, msg: PoseStamped) -> None:
        yaw = _yaw_from_quat(msg.pose.orientation)
        with self._data_lock:
            self._pose = (float(msg.pose.position.x), float(msg.pose.position.y), yaw)
            self._pose_ts = time.monotonic()

    def _latest_frame(self) -> Tuple[Optional[np.ndarray], int, float]:
        if self._grabber is not None:
            return self._grabber.latest()
        with self._data_lock:
            return self._topic_frame, self._topic_frame_id, self._topic_frame_ts

    def _tick(self) -> None:
        now = time.monotonic()
        frame, fid, fts = self._latest_frame()
        camera_ok = frame is not None and (now - fts) <= self.max_frame_age_s

        with self._data_lock:
            laser_pts = list(self._laser_pts)
            laser_frame = self._laser_frame
            laser_ts = self._laser_ts
            pose = self._pose
            pose_ts = self._pose_ts

        pose_ok = pose is not None and (now - pose_ts) <= self.max_pose_age_s
        lidar_fresh = laser_ts > 0.0 and (now - laser_ts) <= self.max_laser_age_s

        if laser_frame in ("base_link", "base_footprint", "laser"):
            pts_robot = laser_pts if lidar_fresh else []
            lidar_ok = lidar_fresh
        else:
            pts_robot = map_to_robot(laser_pts, *pose) if (lidar_fresh and pose_ok) else []
            lidar_ok = lidar_fresh and pose_ok

        cam_dets = []
        img_w = self.intrinsics.calib_width
        work_frame = None
        if camera_ok and frame is not None:
            work_frame = cv2.flip(frame, 1) if self.mirrored else frame.copy()
            img_w = int(work_frame.shape[1])
            cam_dets = self.detector.detect(work_frame)

        outcome = fuse_detections(
            cam_dets=cam_dets,
            img_w=img_w,
            pts_robot=pts_robot,
            robot_pose=pose if pose_ok else None,
            intrinsics=self.intrinsics,
            params=self.params,
        )
        detected = self.hysteresis.step(outcome.detected_raw, now)

        self._publish(now, detected, outcome, camera_ok, lidar_ok, pose_ok)
        if work_frame is not None and self.debug_pub.get_subscription_count() > 0:
            hand_dets: List[HandDetection] = []
            if self.hand_detector is not None:
                hand_dets = self.hand_detector.detect(work_frame)
            with self._data_lock:
                help_hand = dict(self._help_hand) if (self._help_hand and (now - self._help_hand_ts) <= 1.5) else None
            self._publish_debug_image(work_frame, pts_robot, cam_dets, outcome, detected, hand_dets, help_hand)

    def _publish(
        self,
        now: float,
        detected: bool,
        outcome: FusionOutcome,
        camera_ok: bool,
        lidar_ok: bool,
        pose_ok: bool,
    ) -> None:
        if detected != self._last_detected:
            self._last_detected = detected
            if detected and outcome.persons:
                p0 = outcome.persons[0]
                self.get_logger().info(
                    "PERSON IN FRONT: dist=%.2f m bearing=%+.1f deg src=%s conf=%.2f lidar_pts=%d"
                    % (p0.distance_m, p0.bearing_deg, p0.camera_source, p0.camera_conf, p0.lidar_points)
                )
            elif detected:
                self.get_logger().info("PERSON IN FRONT (hysteresis/single-sensor)")
            else:
                self.get_logger().info("front clear")

        b_msg = Bool()
        b_msg.data = detected
        self.detected_pub.publish(b_msg)

        nearest = outcome.persons[0] if outcome.persons else None
        payload = {
            "stamp": round(time.time(), 3),
            "detected": detected,
            "detected_raw": outcome.detected_raw,
            "count": len(outcome.persons),
            "nearest_distance_m": nearest.distance_m if nearest else None,
            "nearest_bearing_deg": nearest.bearing_deg if nearest else None,
            "camera_person": outcome.camera_person,
            "lidar_in_front": outcome.lidar_in_front,
            "camera_ok": camera_ok,
            "lidar_ok": lidar_ok,
            "pose_ok": pose_ok,
            "persons": [
                {
                    "distance_m": p.distance_m,
                    "bearing_deg": p.bearing_deg,
                    "x_robot": p.x_robot,
                    "y_robot": p.y_robot,
                    "x_map": p.x_map,
                    "y_map": p.y_map,
                    "camera_conf": p.camera_conf,
                    "camera_source": p.camera_source,
                    "lidar_points": p.lidar_points,
                    "lidar_width_m": p.lidar_width_m,
                    "bearing_err_deg": p.bearing_err_deg,
                }
                for p in outcome.persons
            ],
        }
        s_msg = String()
        s_msg.data = json.dumps(payload)
        self.state_pub.publish(s_msg)

        p_msg = PoseStamped()
        p_msg.header.stamp = self.get_clock().now().to_msg()
        p_msg.header.frame_id = "base_link"
        if detected and nearest is not None:
            p_msg.pose.position.x = nearest.x_robot
            p_msg.pose.position.y = nearest.y_robot
            half_b = 0.5 * math.radians(nearest.bearing_deg)
            p_msg.pose.orientation.z = math.sin(half_b)
            p_msg.pose.orientation.w = math.cos(half_b)
        else:
            p_msg.pose.orientation.w = 1.0
        self.pose_pub.publish(p_msg)

        if self.marker_pub.get_subscription_count() > 0:
            self._publish_markers(outcome)

    def _publish_markers(self, outcome: FusionOutcome) -> None:
        ma = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        ma.markers.append(clear)
        stamp = self.get_clock().now().to_msg()
        for idx, p in enumerate(outcome.persons):
            if p.x_map is None or p.y_map is None:
                continue
            m = Marker()
            m.header.stamp = stamp
            m.header.frame_id = "map"
            m.ns = "person_front"
            m.id = idx * 2
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = p.x_map
            m.pose.position.y = p.y_map
            m.pose.position.z = 0.75
            m.pose.orientation.w = 1.0
            m.scale.x = 0.45
            m.scale.y = 0.45
            m.scale.z = 1.5
            m.color.r = 1.0
            m.color.g = 0.25
            m.color.b = 0.1
            m.color.a = 0.85
            ma.markers.append(m)

            t = Marker()
            t.header = m.header
            t.ns = "person_front_label"
            t.id = idx * 2 + 1
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x = p.x_map
            t.pose.position.y = p.y_map
            t.pose.position.z = 1.75
            t.pose.orientation.w = 1.0
            t.scale.z = 0.25
            t.color.r = 1.0
            t.color.g = 1.0
            t.color.b = 1.0
            t.color.a = 1.0
            t.text = f"PERSON {p.distance_m:.2f}m"
            ma.markers.append(t)
        self.marker_pub.publish(ma)

    def _publish_debug_image(
        self,
        frame: np.ndarray,
        pts_robot: List[Tuple[float, float]],
        cam_dets,
        outcome: FusionOutcome,
        detected: bool,
        hand_dets: List[HandDetection] = (),
        help_hand: Optional[dict] = None,
    ) -> None:
        h, w = frame.shape[:2]
        front_pts: List[LidarPoint] = filter_front_points(pts_robot, self.params, self.intrinsics)

        # Draw +/- front_cone_deg boundary lines
        cone_rad = math.radians(self.params.front_cone_deg)
        for sign in (-1.0, 1.0):
            u_cone = bearing_to_pixel(sign * cone_rad, w, self.intrinsics)
            if u_cone is not None and 0 <= u_cone < w:
                ui = int(round(u_cone))
                cv2.line(frame, (ui, 44), (ui, h - 10), (180, 180, 180), 1, cv2.LINE_AA)

        # Project LiDAR points onto image
        for p in front_pts:
            u = bearing_to_pixel(p.cam_bearing_rad, w, self.intrinsics)
            if u is None or not (0 <= u < w):
                continue
            v = int(h * 0.68)
            color = (0, 220, 0) if p.range_m < 1.5 else (0, 200, 255)
            cv2.circle(frame, (int(round(u)), v), 4, color, -1)

        # Raw camera detections (Pose / Face)
        for d in cam_dets:
            x0, y0 = int(d.x_min * w), int(d.y_min * h)
            x1, y1 = int(d.x_max * w), int(d.y_max * h)
            cv2.rectangle(frame, (x0, y0), (x1, y1), (255, 180, 0), 2)
            cv2.putText(frame, f"{d.source} {d.conf:.2f}", (x0, max(18, y0 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 180, 0), 1)

        # Hand landmarks + gesture classification (on-demand when live video is open)
        conns = self.hand_detector.connections if self.hand_detector is not None else ()
        for hd in hand_dets:
            trigger_ok = hd.is_largest and hd.label.lower() == "kertas" and hd.conf >= self.hand_min_conf
            if trigger_ok:
                h_col = (0, 220, 0)
            elif hd.is_largest:
                h_col = (0, 230, 255)
            else:
                h_col = (200, 180, 90)
            pts_px = [(int(round(lx * w)), int(round(ly * h))) for lx, ly in hd.landmarks]
            for i0, i1 in conns:
                if i0 < len(pts_px) and i1 < len(pts_px):
                    cv2.line(frame, pts_px[i0], pts_px[i1], h_col, 1 if not hd.is_largest else 2, cv2.LINE_AA)
            for px, py in pts_px:
                cv2.circle(frame, (px, py), 3 if hd.is_largest else 2, (255, 255, 255), -1)
            hx0, hy0, hx1, hy1 = int(hd.x_min * w), int(hd.y_min * h), int(hd.x_max * w), int(hd.y_max * h)
            cv2.rectangle(frame, (hx0, hy0), (hx1, hy1), h_col, 2 if hd.is_largest else 1)
            pct = int(round(hd.conf * 100.0))
            if trigger_ok:
                htxt = f"HAND: {hd.label} {pct}% [OK]"
            elif hd.is_largest and hd.label.lower() == "kertas":
                htxt = f"HAND: {hd.label} {pct}% (<{int(round(self.hand_min_conf * 100))}%)"
            elif hd.is_largest:
                htxt = f"HAND: {hd.label} {pct}%"
            else:
                htxt = f"2nd hand: {hd.label} {pct}%"
            cv2.putText(frame, htxt, (hx0, max(20, hy0 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.58, h_col, 2)

        # Matched fused person(s)
        for fp in outcome.persons:
            x0, y0, x1, y1 = [int(fp.bbox[0] * w), int(fp.bbox[1] * h), int(fp.bbox[2] * w), int(fp.bbox[3] * h)]
            cv2.rectangle(frame, (x0, y0), (x1, y1), (0, 0, 255), 3)
            cv2.putText(
                frame,
                f"PERSON {fp.distance_m:.2f}m ({fp.bearing_deg:+.1f}deg, {fp.lidar_points}pts)",
                (x0, min(h - 10, y1 + 22)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.58,
                (0, 0, 255),
                2,
            )

        # Mini top-down radar inset (top-right)
        sz = min(140, max(96, h // 3))
        rx0, ry0 = w - sz - 10, 10
        roi = frame[ry0:ry0 + sz, rx0:rx0 + sz]
        overlay = roi.copy()
        cv2.rectangle(overlay, (0, 0), (sz, sz), (25, 30, 35), -1)
        cv2.addWeighted(overlay, 0.72, roi, 0.28, 0, roi)
        cv2.rectangle(frame, (rx0, ry0), (rx0 + sz, ry0 + sz), (120, 130, 140), 1)
        cx_r, cy_r = rx0 + sz // 2, ry0 + sz - 10
        px_per_m = (sz - 22) / max(1.0, self.params.max_range_m)
        for rm in (1.0, 2.0, 3.0):
            if rm <= self.params.max_range_m:
                cv2.circle(frame, (cx_r, cy_r), int(rm * px_per_m), (70, 80, 90), 1)
        for sign in (-1.0, 1.0):
            ex = int(cx_r - sign * self.params.max_range_m * math.sin(cone_rad) * px_per_m)
            ey = int(cy_r - self.params.max_range_m * math.cos(cone_rad) * px_per_m)
            cv2.line(frame, (cx_r, cy_r), (ex, ey), (90, 105, 120), 1)
        for p in front_pts:
            px = int(cx_r - p.left * px_per_m)
            py = int(cy_r - p.fwd * px_per_m)
            if rx0 < px < rx0 + sz and ry0 < py < ry0 + sz:
                cv2.circle(frame, (px, py), 2, (0, 210, 255), -1)
        for fp in outcome.persons:
            px = int(cx_r - fp.y_robot * px_per_m)
            py = int(cy_r - fp.x_robot * px_per_m)
            if rx0 < px < rx0 + sz and ry0 < py < ry0 + sz:
                cv2.circle(frame, (px, py), 5, (0, 0, 255), -1)
        cv2.circle(frame, (cx_r, cy_r), 3, (255, 255, 255), -1)

        status = "PERSON IN FRONT" if detected else "CLEAR"
        if detected and outcome.persons:
            status += f" {outcome.persons[0].distance_m:.2f}m"
        elif outcome.camera_person and not outcome.lidar_in_front:
            status += " (cam only)"
        elif outcome.lidar_in_front and not outcome.camera_person:
            status += " (lidar obj)"
        cv2.putText(frame, status, (14, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255) if detected else (0, 220, 0), 2)
        if help_hand is not None:
            if help_hand.get("present"):
                hlbl = str(help_hand.get("label", "?"))
                hcnf = float(help_hand.get("confidence", 0.0))
                hok = hlbl.lower() == "kertas" and hcnf >= self.hand_min_conf
                ht = f"HELP HAND: {hlbl} {int(round(hcnf * 100))}%" + (" [TRIGGER]" if hok else "")
                hc = (0, 220, 0) if hok else (0, 230, 255)
            else:
                ht, hc = "HELP HAND: no hand", (180, 180, 180)
            cv2.putText(frame, ht, (14, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.65, hc, 2)
        elif hand_dets:
            top_h = next((x for x in hand_dets if x.is_largest), hand_dets[0])
            hok = top_h.label.lower() == "kertas" and top_h.conf >= self.hand_min_conf
            ht = f"HAND: {top_h.label} {int(round(top_h.conf * 100))}%" + (" [OK]" if hok else "")
            cv2.putText(frame, ht, (14, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 220, 0) if hok else (0, 230, 255), 2)

        if w > 640:
            nh = max(1, int(round(h * 640.0 / w)))
            frame = cv2.resize(frame, (640, nh))

        ok, enc = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if ok:
            msg = CompressedImage()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.format = "jpeg"
            msg.data = enc.tobytes()
            self.debug_pub.publish(msg)

    def destroy_node(self) -> bool:
        if self._grabber is not None:
            self._grabber.stop()
        self.detector.close()
        if self.hand_detector is not None:
            self.hand_detector.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = PersonFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
