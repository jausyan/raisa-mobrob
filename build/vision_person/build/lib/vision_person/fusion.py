"""Pure Camera + LiDAR fusion logic for detecting a person in front of RAISA.

Coordinate conventions (matching reeman_bridge and vision_face):
  - Robot frame (base_link): +x forward, +y left, bearing = atan2(y, x) (+ = left, - = right, rad)
  - Map frame: +x, +y in metres, robot yaw in radians
  - Camera image (after un-mirroring if mirrored=True): u in [0, img_w), u=0 is LEFT (+bearing)
"""
from dataclasses import dataclass, field
import math
from typing import Iterable, List, Optional, Sequence, Tuple


def wrap_angle(angle: float) -> float:
    """Wrap angle to (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp01(value: float) -> float:
    return max(0.0, min(1.0, float(value)))


@dataclass(frozen=True)
class CameraIntrinsics:
    calib_width: int = 960
    calib_height: int = 540
    fx: float = 712.9663024127308
    cx: float = 499.3825459463081
    camera_offset_x_m: float = 0.0
    camera_offset_y_m: float = 0.0
    camera_yaw_offset_deg: float = 0.0

    def scaled_fx_cx(self, img_w: int) -> Tuple[float, float]:
        if img_w <= 0 or self.calib_width <= 0:
            return self.fx, self.cx
        s = float(img_w) / float(self.calib_width)
        return self.fx * s, self.cx * s


@dataclass(frozen=True)
class CameraDetection:
    """Normalized [0..1] bounding box in the un-mirrored camera image."""
    x_min: float
    y_min: float
    x_max: float
    y_max: float
    conf: float
    source: str = "pose"  # "pose" | "face" | "pose+face"


@dataclass(frozen=True)
class LidarPoint:
    fwd: float
    left: float
    range_m: float
    bearing_rad: float
    cam_bearing_rad: float


@dataclass(frozen=True)
class LidarCluster:
    centroid_fwd: float
    centroid_left: float
    min_range_m: float
    range_m: float
    bearing_rad: float
    bearing_min: float
    bearing_max: float
    width_m: float
    point_count: int


@dataclass(frozen=True)
class FusionParams:
    front_cone_deg: float = 35.0
    min_range_m: float = 0.25
    max_range_m: float = 4.0
    cluster_radius_m: float = 0.18
    min_cluster_points: int = 2
    max_cluster_width_m: float = 1.10
    bearing_pad_deg: float = 6.0
    min_camera_conf: float = 0.55
    require_both: bool = True


@dataclass(frozen=True)
class FusedPerson:
    distance_m: float
    bearing_deg: float
    x_robot: float
    y_robot: float
    x_map: Optional[float]
    y_map: Optional[float]
    camera_conf: float
    camera_source: str
    lidar_points: int
    lidar_width_m: float
    bearing_err_deg: float
    bbox: Tuple[float, float, float, float]


@dataclass
class FusionOutcome:
    detected_raw: bool
    camera_person: bool
    lidar_in_front: bool
    persons: List[FusedPerson] = field(default_factory=list)


def map_to_robot(
    pts_map: Iterable[Tuple[float, float]],
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
) -> List[Tuple[float, float]]:
    """Transform 2D points from map frame to robot frame (+x forward, +y left)."""
    c = math.cos(robot_yaw)
    s = math.sin(robot_yaw)
    out: List[Tuple[float, float]] = []
    for px, py in pts_map:
        if not (math.isfinite(px) and math.isfinite(py)):
            continue
        dx = px - robot_x
        dy = py - robot_y
        fwd = c * dx + s * dy
        left = -s * dx + c * dy
        out.append((fwd, left))
    return out


def robot_to_map(
    x_robot: float,
    y_robot: float,
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
) -> Tuple[float, float]:
    c = math.cos(robot_yaw)
    s = math.sin(robot_yaw)
    return (robot_x + c * x_robot - s * y_robot, robot_y + s * x_robot + c * y_robot)


def pixel_to_bearing(u: float, img_w: int, intrinsics: CameraIntrinsics) -> float:
    """Horizontal bearing (+ = left, rad) for pixel column u in un-mirrored image."""
    fx, cx = intrinsics.scaled_fx_cx(img_w)
    if fx <= 1e-6:
        return 0.0
    yaw_off = math.radians(intrinsics.camera_yaw_offset_deg)
    return wrap_angle(math.atan2(cx - u, fx) + yaw_off)


def bearing_to_pixel(bearing_rad: float, img_w: int, intrinsics: CameraIntrinsics) -> Optional[float]:
    """Project camera-relative bearing (+ = left, rad) onto pixel column u."""
    fx, cx = intrinsics.scaled_fx_cx(img_w)
    rel = wrap_angle(bearing_rad - math.radians(intrinsics.camera_yaw_offset_deg))
    if abs(rel) >= (math.pi / 2.0 - 0.05):
        return None
    return cx - fx * math.tan(rel)


def camera_box_bearings(
    det: CameraDetection,
    img_w: int,
    intrinsics: CameraIntrinsics,
) -> Tuple[float, float, float]:
    """Return (bearing_min, bearing_center, bearing_max) in radians (+ = left)."""
    u_left = clamp01(det.x_min) * float(img_w)
    u_right = clamp01(det.x_max) * float(img_w)
    u_center = 0.5 * (u_left + u_right)
    b_max = pixel_to_bearing(u_left, img_w, intrinsics)
    b_min = pixel_to_bearing(u_right, img_w, intrinsics)
    b_ctr = pixel_to_bearing(u_center, img_w, intrinsics)
    if b_min > b_max:
        b_min, b_max = b_max, b_min
    return b_min, b_ctr, b_max


def merge_camera_detections(
    dets: Sequence[CameraDetection],
    overlap_thresh: float = 0.40,
) -> List[CameraDetection]:
    """Merge overlapping detections (e.g. Pose + Face of the same person)."""
    ordered = sorted(
        dets,
        key=lambda d: (0 if d.source == "pose" else 1, -d.conf),
    )
    merged: List[CameraDetection] = []
    for d in ordered:
        matched_idx = -1
        for i, m in enumerate(merged):
            ix0 = max(d.x_min, m.x_min)
            ix1 = min(d.x_max, m.x_max)
            inter_w = max(0.0, ix1 - ix0)
            min_w = max(1e-6, min(d.x_max - d.x_min, m.x_max - m.x_min))
            iy0 = max(d.y_min, m.y_min)
            iy1 = min(d.y_max, m.y_max)
            inter_h = max(0.0, iy1 - iy0)
            min_h = max(1e-6, min(d.y_max - d.y_min, m.y_max - m.y_min))
            if (inter_w / min_w) >= overlap_thresh and (inter_h / min_h) >= 0.25:
                matched_idx = i
                break
        if matched_idx < 0:
            merged.append(d)
        else:
            m = merged[matched_idx]
            src = m.source if m.source == d.source else "pose+face"
            if m.source == "pose" and d.source == "face":
                nx0, ny0, nx1, ny1 = m.x_min, min(m.y_min, d.y_min), m.x_max, max(m.y_max, d.y_max)
            else:
                nx0 = min(m.x_min, d.x_min)
                ny0 = min(m.y_min, d.y_min)
                nx1 = max(m.x_max, d.x_max)
                ny1 = max(m.y_max, d.y_max)
            merged[matched_idx] = CameraDetection(
                x_min=clamp01(nx0),
                y_min=clamp01(ny0),
                x_max=clamp01(nx1),
                y_max=clamp01(ny1),
                conf=max(m.conf, d.conf),
                source=src,
            )
    return merged


def filter_front_points(
    pts_robot: Iterable[Tuple[float, float]],
    params: FusionParams,
    intrinsics: CameraIntrinsics,
) -> List[LidarPoint]:
    """Filter robot-frame LiDAR points to the forward cone and range limits."""
    max_cone = math.radians(params.front_cone_deg + params.bearing_pad_deg + 10.0)
    yaw_off = math.radians(intrinsics.camera_yaw_offset_deg)
    out: List[LidarPoint] = []
    for fwd, left in pts_robot:
        if not (math.isfinite(fwd) and math.isfinite(left)):
            continue
        r = math.hypot(fwd, left)
        if r < params.min_range_m or r > params.max_range_m:
            continue
        bearing = math.atan2(left, fwd)
        dx_cam = fwd - intrinsics.camera_offset_x_m
        dy_cam = left - intrinsics.camera_offset_y_m
        if dx_cam <= 0.05:
            continue
        cam_bearing = wrap_angle(math.atan2(dy_cam, dx_cam) - yaw_off)
        if abs(bearing) > max_cone and abs(cam_bearing) > max_cone:
            continue
        out.append(LidarPoint(fwd=fwd, left=left, range_m=r, bearing_rad=bearing, cam_bearing_rad=cam_bearing))
    return out


def cluster_lidar_points(
    pts: Sequence[LidarPoint],
    cluster_radius_m: float,
    min_points: int,
) -> List[LidarCluster]:
    """Order-independent Euclidean clustering via spatial hash."""
    n = len(pts)
    if n < min_points or cluster_radius_m <= 0.0:
        return []

    grid = {}
    r_sq = cluster_radius_m * cluster_radius_m
    inv_r = 1.0 / cluster_radius_m
    for idx, p in enumerate(pts):
        gx = math.floor(p.fwd * inv_r)
        gy = math.floor(p.left * inv_r)
        grid.setdefault((gx, gy), []).append(idx)

    visited = [False] * n
    clusters: List[LidarCluster] = []
    for i in range(n):
        if visited[i]:
            continue
        visited[i] = True
        queue = [i]
        comp: List[LidarPoint] = []
        head = 0
        while head < len(queue):
            cur = queue[head]
            head += 1
            p = pts[cur]
            comp.append(p)
            gx = math.floor(p.fwd * inv_r)
            gy = math.floor(p.left * inv_r)
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for nb in grid.get((gx + dx, gy + dy), ()):
                        if visited[nb]:
                            continue
                        q = pts[nb]
                        df = p.fwd - q.fwd
                        dl = p.left - q.left
                        if (df * df + dl * dl) <= r_sq:
                            visited[nb] = True
                            queue.append(nb)
        if len(comp) < min_points:
            continue
        min_f = min(p.fwd for p in comp)
        max_f = max(p.fwd for p in comp)
        min_l = min(p.left for p in comp)
        max_l = max(p.left for p in comp)
        sf = sum(p.fwd for p in comp) / len(comp)
        sl = sum(p.left for p in comp) / len(comp)
        min_r = min(p.range_m for p in comp)
        b_min = min(p.cam_bearing_rad for p in comp)
        b_max = max(p.cam_bearing_rad for p in comp)
        width_m = math.hypot(max_f - min_f, max_l - min_l)
        clusters.append(
            LidarCluster(
                centroid_fwd=sf,
                centroid_left=sl,
                min_range_m=min_r,
                range_m=math.hypot(sf, sl),
                bearing_rad=math.atan2(sl, sf),
                bearing_min=b_min,
                bearing_max=b_max,
                width_m=width_m,
                point_count=len(comp),
            )
        )
    clusters.sort(key=lambda c: c.min_range_m)
    return clusters


def _intervals_overlap(a0: float, a1: float, b0: float, b1: float) -> bool:
    return max(a0, b0) <= min(a1, b1)


def _foreground_slice_match(
    pts: Sequence[LidarPoint],
    b_min: float,
    b_max: float,
    params: FusionParams,
) -> Optional[LidarCluster]:
    """Fallback when a person stands near a wall/desk: extract nearest foreground slice inside bbox bearing."""
    in_slice = [p for p in pts if b_min <= p.cam_bearing_rad <= b_max]
    if len(in_slice) < params.min_cluster_points:
        return None
    in_slice.sort(key=lambda p: p.range_m)
    nearest_r = in_slice[0].range_m
    fg = [p for p in in_slice if p.range_m <= nearest_r + max(0.35, params.cluster_radius_m * 2.0)]
    if len(fg) < params.min_cluster_points:
        return None
    min_f = min(p.fwd for p in fg)
    max_f = max(p.fwd for p in fg)
    min_l = min(p.left for p in fg)
    max_l = max(p.left for p in fg)
    width_m = math.hypot(max_f - min_f, max_l - min_l)
    if width_m > params.max_cluster_width_m:
        return None
    sf = sum(p.fwd for p in fg) / len(fg)
    sl = sum(p.left for p in fg) / len(fg)
    return LidarCluster(
        centroid_fwd=sf,
        centroid_left=sl,
        min_range_m=nearest_r,
        range_m=math.hypot(sf, sl),
        bearing_rad=math.atan2(sl, sf),
        bearing_min=min(p.cam_bearing_rad for p in fg),
        bearing_max=max(p.cam_bearing_rad for p in fg),
        width_m=width_m,
        point_count=len(fg),
    )


def fuse_detections(
    cam_dets: Sequence[CameraDetection],
    img_w: int,
    pts_robot: Iterable[Tuple[float, float]],
    robot_pose: Optional[Tuple[float, float, float]],
    intrinsics: CameraIntrinsics,
    params: FusionParams,
) -> FusionOutcome:
    """Fuse camera person detections with robot-frame LiDAR points."""
    front_cone_rad = math.radians(params.front_cone_deg)
    pad_rad = math.radians(params.bearing_pad_deg)

    front_pts = filter_front_points(pts_robot, params, intrinsics)
    clusters = cluster_lidar_points(front_pts, params.cluster_radius_m, params.min_cluster_points)

    lidar_in_front = any(
        abs(p.bearing_rad) <= front_cone_rad for p in front_pts
    ) and len(front_pts) >= params.min_cluster_points

    merged_cam = merge_camera_detections([d for d in cam_dets if d.conf >= params.min_camera_conf])
    cam_in_front: List[Tuple[CameraDetection, float, float, float]] = []
    for d in merged_cam:
        b_min, b_ctr, b_max = camera_box_bearings(d, img_w, intrinsics)
        if _intervals_overlap(b_min, b_max, -front_cone_rad, front_cone_rad):
            cam_in_front.append((d, b_min, b_ctr, b_max))

    camera_person = len(cam_in_front) > 0
    fused: List[FusedPerson] = []

    for det, b_min, b_ctr, b_max in cam_in_front:
        w_min = b_min - pad_rad
        w_max = b_max + pad_rad
        compact = [
            c for c in clusters
            if c.width_m <= params.max_cluster_width_m
            and _intervals_overlap(c.bearing_min, c.bearing_max, w_min, w_max)
        ]
        matched: Optional[LidarCluster] = None
        if compact:
            compact.sort(key=lambda c: (c.min_range_m + 0.5 * abs(wrap_angle(c.bearing_rad - b_ctr))))
            matched = compact[0]
        else:
            matched = _foreground_slice_match(front_pts, w_min, w_max, params)

        if matched is not None:
            xm, ym = (
                robot_to_map(matched.centroid_fwd, matched.centroid_left, *robot_pose)
                if robot_pose is not None
                else (None, None)
            )
            fused.append(
                FusedPerson(
                    distance_m=round(matched.range_m, 3),
                    bearing_deg=round(math.degrees(matched.bearing_rad), 2),
                    x_robot=round(matched.centroid_fwd, 3),
                    y_robot=round(matched.centroid_left, 3),
                    x_map=round(xm, 3) if xm is not None else None,
                    y_map=round(ym, 3) if ym is not None else None,
                    camera_conf=round(det.conf, 3),
                    camera_source=det.source,
                    lidar_points=matched.point_count,
                    lidar_width_m=round(matched.width_m, 3),
                    bearing_err_deg=round(math.degrees(abs(wrap_angle(matched.bearing_rad - b_ctr))), 2),
                    bbox=(round(det.x_min, 3), round(det.y_min, 3), round(det.x_max, 3), round(det.y_max, 3)),
                )
            )

    fused.sort(key=lambda p: p.distance_m)
    if params.require_both:
        detected_raw = len(fused) > 0
    else:
        detected_raw = camera_person or lidar_in_front

    return FusionOutcome(
        detected_raw=detected_raw,
        camera_person=camera_person,
        lidar_in_front=lidar_in_front,
        persons=fused,
    )


class DetectionHysteresis:
    """Temporal filter requiring N consecutive hits and holding briefly across dropped frames."""

    def __init__(self, confirm_frames: int = 2, hold_s: float = 0.45):
        self.confirm_frames = max(1, int(confirm_frames))
        self.hold_s = max(0.0, float(hold_s))
        self._hits = 0
        self._active = False
        self._last_hit_t = -1e9

    def step(self, detected_raw: bool, t: float) -> bool:
        if detected_raw:
            self._hits += 1
            self._last_hit_t = t
            if self._hits >= self.confirm_frames:
                self._active = True
        else:
            self._hits = 0
            if self._active and (t - self._last_hit_t) > self.hold_s:
                self._active = False
        return self._active

    def reset(self) -> None:
        self._hits = 0
        self._active = False
        self._last_hit_t = -1e9
