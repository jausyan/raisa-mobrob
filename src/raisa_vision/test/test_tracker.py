import os
import tempfile

import cv2
import numpy as np

from raisa_vision.calibrate_camera import (
    calibrate_from_corners,
    make_board_object_points,
    save_calibration_yaml,
)
from raisa_vision.gst_streamer import annotate_frame
from raisa_vision.pnp import (
    MODEL_POINTS_M,
    camera_matrix,
    load_calibration_yaml,
    solve_face_pnp,
)
from raisa_vision.tracker import FaceBox, FaceLockTracker


def test_lock_largest_and_stay_locked() -> None:
    tr = FaceLockTracker(max_jump=0.25, stale_sec=0.2, lock_hold_sec=0.8, ema_alpha=1.0)

    # Three faces visible: picks the largest (cx=0.30, w=0.20, h=0.25).
    f1 = FaceBox(0.10, 0.50, 0.08, 0.10)
    f2 = FaceBox(0.30, 0.50, 0.20, 0.25)
    f3 = FaceBox(0.80, 0.50, 0.12, 0.15)
    got = tr.update([f1, f2, f3], now=1.0)
    assert got is not None and abs(got.cx - 0.30) < 1e-6

    # Target moves slightly, while a much larger distracting face appears elsewhere:
    # must stay locked onto the original face.
    f2_moved = FaceBox(0.35, 0.52, 0.21, 0.25)
    f_big_other = FaceBox(0.85, 0.50, 0.35, 0.40)
    got = tr.update([f2_moved, f_big_other], now=1.1)
    assert got is not None and abs(got.cx - 0.35) < 1e-6

    # Brief dropout (<= stale_sec): bridges frame without jumping to f_big_other.
    got = tr.update([f_big_other], now=1.2)
    assert got is not None and abs(got.cx - 0.35) < 1e-6

    # Medium dropout (stale_sec < dt <= lock_hold_sec): returns None, still does NOT hijack.
    got = tr.update([f_big_other], now=1.5)
    assert got is None

    # After lock_hold_sec expires: unlocks and locks onto remaining largest face.
    got = tr.update([f_big_other], now=2.1)
    assert got is not None and abs(got.cx - 0.85) < 1e-6


def test_solve_pnp_m() -> None:
    w_px, h_px = 960, 540
    K = camera_matrix(w_px, h_px, 70.4)
    dist = np.zeros((4, 1), dtype=np.float64)
    rvec = np.array([[0.05], [-0.10], [0.0]], dtype=np.float64)
    tvec = np.array([[0.12], [-0.05], [1.20]], dtype=np.float64)
    proj, _ = cv2.projectPoints(MODEL_POINTS_M, rvec, tvec, K, dist)
    pose = solve_face_pnp(proj.reshape(-1, 2), w_px, h_px, 70.4)
    assert pose is not None
    assert abs(pose.x_m - 0.12) < 0.005, pose
    assert abs(pose.y_m - (-0.05)) < 0.005, pose
    assert abs(pose.z_m - 1.20) < 0.01, pose
    assert pose.bearing_deg < 0.0, pose  # x_m > 0 = robot right -> negative bearing


def test_checkerboard_calibration_and_yaml_roundtrip() -> None:
    w_px, h_px = 960, 540
    cols, rows, sq = 9, 6, 0.025
    K_true = camera_matrix(w_px, h_px, 68.0)
    dist_true = np.array([0.05, -0.10, 0.0, 0.0, 0.0], dtype=np.float64)
    objp = make_board_object_points(cols, rows, sq)

    views = [
        (np.array([[0.1], [-0.2], [0.05]]), np.array([[-0.12], [-0.08], [0.60]])),
        (np.array([[-0.2], [0.15], [-0.1]]), np.array([[0.05], [-0.05], [0.75]])),
        (np.array([[0.25], [0.2], [0.12]]), np.array([[-0.05], [0.04], [0.85]])),
        (np.array([[-0.1], [-0.25], [-0.15]]), np.array([[0.10], [0.02], [0.65]])),
        (np.array([[0.05], [0.05], [0.20]]), np.array([[0.0], [-0.02], [0.55]])),
    ]
    corners = [cv2.projectPoints(objp, r, t, K_true, dist_true)[0] for r, t in views]
    calib = calibrate_from_corners(corners, (w_px, h_px), cols, rows, sq)
    assert calib.reproj_error_px < 0.1, calib
    assert abs(calib.K[0, 0] - K_true[0, 0]) < 5.0, calib

    with tempfile.TemporaryDirectory() as tmp:
        yaml_path = os.path.join(tmp, 'calib.yaml')
        save_calibration_yaml(yaml_path, calib, cols, rows, sq, len(views))
        loaded = load_calibration_yaml(yaml_path)
        assert loaded is not None
        assert loaded.width == w_px and loaded.height == h_px
        t_face = np.array([[-0.10], [0.03], [1.40]], dtype=np.float64)
        r_face = np.zeros((3, 1), dtype=np.float64)
        proj, _ = cv2.projectPoints(MODEL_POINTS_M, r_face, t_face, K_true, dist_true)
        pose = solve_face_pnp(proj.reshape(-1, 2), w_px, h_px, calib=loaded)
        assert pose is not None and abs(pose.z_m - 1.40) < 0.02, pose


def test_annotate_frame() -> None:
    blank = np.zeros((540, 960, 3), dtype=np.uint8)
    target = FaceBox(0.45, 0.50, 0.20, 0.30)
    out = annotate_frame(blank, [target], target)
    assert out.shape == blank.shape
    assert int(out.sum()) > 0


if __name__ == '__main__':
    test_lock_largest_and_stay_locked()
    test_solve_pnp_m()
    test_checkerboard_calibration_and_yaml_roundtrip()
    test_annotate_frame()
    print('test_tracker OK')
