from dataclasses import dataclass
import math
import os
from typing import Optional

import cv2
import numpy as np
import yaml

from raisa_vision.tracker import FaceBox

# MediaPipe FaceMesh indices: nose tip, chin, right eye outer, left eye outer, right mouth, left mouth.
LANDMARK_IDS = (1, 152, 33, 263, 61, 291)

# Canonical adult 3D face model in meters (OpenCV camera axes: +X right, +Y down, +Z away from camera).
MODEL_POINTS_M = np.array(
    [
        (0.0, 0.0, 0.0),         # nose tip
        (0.0, 0.063, 0.025),     # chin
        (-0.045, -0.032, 0.026), # right eye outer corner (image left)
        (0.045, -0.032, 0.026),  # left eye outer corner (image right)
        (-0.026, 0.029, 0.022),  # right mouth corner (image left)
        (0.026, 0.029, 0.022),   # left mouth corner (image right)
    ],
    dtype=np.float64,
)

DEFAULT_CALIB_PATH = os.path.expanduser('~/.ros/raisa_c922_calib.yaml')


@dataclass(frozen=True)
class CameraIntrinsics:
    """Calibrated camera matrix and distortion coefficients for a reference resolution."""

    K: np.ndarray
    dist: np.ndarray
    width: int
    height: int
    reproj_error_px: float = 0.0

    def scaled_matrix(self, w_px: int, h_px: int) -> np.ndarray:
        if self.width <= 0 or self.height <= 0 or (w_px == self.width and h_px == self.height):
            return self.K
        sx = float(w_px) / float(self.width)
        sy = float(h_px) / float(self.height)
        K = self.K.copy()
        K[0, 0] *= sx
        K[0, 2] *= sx
        K[1, 1] *= sy
        K[1, 2] *= sy
        return K


@dataclass(frozen=True)
class FacePoseM:
    """3D face position in meters and orientation in degrees."""

    x_m: float
    y_m: float
    z_m: float
    pitch_deg: float
    yaw_deg: float
    bearing_deg: float
    landmarks_px: tuple[tuple[int, int], ...] = ()
    method: str = 'pnp'


def camera_matrix(w_px: int, h_px: int, hfov_deg: float = 70.4) -> np.ndarray:
    # shortcut: uses nominal C922 HFOV (70.4 deg) and zero distortion when no calibration YAML is present
    fx = (float(w_px) * 0.5) / math.tan(math.radians(hfov_deg * 0.5))
    return np.array(
        [
            [fx, 0.0, float(w_px) * 0.5],
            [0.0, fx, float(h_px) * 0.5],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


def load_calibration_yaml(path: str) -> Optional[CameraIntrinsics]:
    expanded = os.path.expanduser(path)
    if not expanded or not os.path.isfile(expanded):
        return None
    with open(expanded, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict):
        return None
    K = np.array(data['camera_matrix']['data'], dtype=np.float64).reshape(3, 3)
    dist_vals = data['distortion_coefficients']['data']
    dist = np.array(dist_vals, dtype=np.float64).reshape(-1, 1)
    return CameraIntrinsics(
        K=K,
        dist=dist,
        width=int(data['image_width']),
        height=int(data['image_height']),
        reproj_error_px=float(data.get('reprojection_error_px', 0.0)),
    )


def _resolve_intrinsics(
    w_px: int,
    h_px: int,
    hfov_deg: float,
    calib: Optional[CameraIntrinsics],
) -> tuple[np.ndarray, np.ndarray]:
    if calib is not None:
        return calib.scaled_matrix(w_px, h_px), calib.dist
    return camera_matrix(w_px, h_px, hfov_deg), np.zeros((4, 1), dtype=np.float64)


def solve_face_pnp(
    pts_2d: np.ndarray,
    w_px: int,
    h_px: int,
    hfov_deg: float = 70.4,
    calib: Optional[CameraIntrinsics] = None,
) -> Optional[FacePoseM]:
    pts = np.asarray(pts_2d, dtype=np.float64).reshape(-1, 2)
    if pts.shape != (6, 2):
        return None

    K, dist = _resolve_intrinsics(w_px, h_px, hfov_deg, calib)
    rvec_init = np.zeros((3, 1), dtype=np.float64)
    tvec_init = np.array([[0.0], [0.0], [1.0]], dtype=np.float64)

    ok, rvec, tvec = cv2.solvePnP(
        MODEL_POINTS_M,
        pts,
        K,
        dist,
        rvec=rvec_init,
        tvec=tvec_init,
        useExtrinsicGuess=True,
        flags=cv2.SOLVEPNP_ITERATIVE,
    )
    if not ok:
        return None

    x_m, y_m, z_m = (float(v) for v in tvec.ravel())
    if not (0.10 <= z_m <= 6.0):
        return None

    rmat, _ = cv2.Rodrigues(rvec)
    angles, *_ = cv2.RQDecomp3x3(rmat)
    pitch_deg = float(angles[0])
    yaw_deg = float(angles[1])
    # Positive bearing when face is to robot's left (x_m < 0), matching ROS yaw sign.
    bearing_deg = math.degrees(math.atan2(-x_m, z_m))
    lm_px = tuple((int(round(u)), int(round(v))) for u, v in pts)

    return FacePoseM(
        x_m=x_m,
        y_m=y_m,
        z_m=z_m,
        pitch_deg=pitch_deg,
        yaw_deg=yaw_deg,
        bearing_deg=bearing_deg,
        landmarks_px=lm_px,
        method='pnp',
    )


def estimate_pinhole_m(
    box: FaceBox,
    w_px: int,
    h_px: int,
    hfov_deg: float = 70.4,
    face_width_m: float = 0.15,
    calib: Optional[CameraIntrinsics] = None,
) -> FacePoseM:
    K, _ = _resolve_intrinsics(w_px, h_px, hfov_deg, calib)
    fx = float(K[0, 0])
    fy = float(K[1, 1])
    cx_cam = float(K[0, 2])
    cy_cam = float(K[1, 2])
    box_w_px = max(1.0, box.w * float(w_px))
    z_m = max(0.10, min(6.0, (face_width_m * fx) / box_w_px))
    x_m = (box.cx * float(w_px) - cx_cam) * z_m / fx
    y_m = (box.cy * float(h_px) - cy_cam) * z_m / fy
    bearing_deg = math.degrees(math.atan2(-x_m, z_m))
    return FacePoseM(
        x_m=x_m,
        y_m=y_m,
        z_m=z_m,
        pitch_deg=0.0,
        yaw_deg=0.0,
        bearing_deg=bearing_deg,
        landmarks_px=(),
        method='pinhole',
    )


def smooth_pose(
    prev: Optional[FacePoseM],
    cur: FacePoseM,
    alpha: float = 0.5,
) -> FacePoseM:
    if prev is None:
        return cur
    a = max(0.05, min(1.0, float(alpha)))
    return FacePoseM(
        x_m=a * cur.x_m + (1.0 - a) * prev.x_m,
        y_m=a * cur.y_m + (1.0 - a) * prev.y_m,
        z_m=a * cur.z_m + (1.0 - a) * prev.z_m,
        pitch_deg=a * cur.pitch_deg + (1.0 - a) * prev.pitch_deg,
        yaw_deg=a * cur.yaw_deg + (1.0 - a) * prev.yaw_deg,
        bearing_deg=a * cur.bearing_deg + (1.0 - a) * prev.bearing_deg,
        landmarks_px=cur.landmarks_px,
        method=cur.method,
    )
