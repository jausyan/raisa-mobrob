import argparse
import os
import time
from typing import Optional

import cv2
import numpy as np
import yaml

from raisa_vision.gst_streamer import LocalMjpegServer
from raisa_vision.pnp import DEFAULT_CALIB_PATH, CameraIntrinsics


def make_board_object_points(cols: int, rows: int, square_m: float) -> np.ndarray:
    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * float(square_m)
    return objp


def calibrate_from_corners(
    corners_list: list[np.ndarray],
    image_size: tuple[int, int],
    cols: int,
    rows: int,
    square_m: float,
) -> CameraIntrinsics:
    if len(corners_list) < 3:
        raise ValueError(f'Need at least 3 checkerboard views, got {len(corners_list)}')

    objp = make_board_object_points(cols, rows, square_m)
    objpoints = [objp] * len(corners_list)
    imgpoints = [np.asarray(c, dtype=np.float32).reshape(-1, 1, 2) for c in corners_list]

    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(
        objpoints, imgpoints, image_size, None, None
    )
    return CameraIntrinsics(
        K=np.asarray(K, dtype=np.float64),
        dist=np.asarray(dist, dtype=np.float64).reshape(-1, 1),
        width=int(image_size[0]),
        height=int(image_size[1]),
        reproj_error_px=float(rms),
    )


def save_calibration_yaml(
    path: str,
    calib: CameraIntrinsics,
    cols: int,
    rows: int,
    square_m: float,
    samples: int,
) -> str:
    expanded = os.path.expanduser(path)
    parent = os.path.dirname(expanded)
    if parent:
        os.makedirs(parent, exist_ok=True)
    payload = {
        'camera_name': 'raisa_c922',
        'image_width': int(calib.width),
        'image_height': int(calib.height),
        'checkerboard_cols': int(cols),
        'checkerboard_rows': int(rows),
        'square_size_m': float(square_m),
        'samples': int(samples),
        'reprojection_error_px': round(float(calib.reproj_error_px), 6),
        'camera_matrix': {
            'rows': 3,
            'cols': 3,
            'data': [float(v) for v in calib.K.reshape(-1)],
        },
        'distortion_coefficients': {
            'rows': 1,
            'cols': int(calib.dist.size),
            'data': [float(v) for v in calib.dist.reshape(-1)],
        },
    }
    with open(expanded, 'w', encoding='utf-8') as f:
        yaml.safe_dump(payload, f, sort_keys=False)
    return expanded


def _is_novel_view(
    corners: np.ndarray,
    accepted: list[np.ndarray],
    w_px: int,
) -> bool:
    if not accepted:
        return True
    pts = corners.reshape(-1, 2)
    min_shift = 0.04 * float(w_px)
    for prev in accepted:
        mean_disp = float(np.linalg.norm(pts - prev.reshape(-1, 2), axis=1).mean())
        if mean_disp < min_shift:
            return False
    return True


def _start_preview_server(preferred_port: int) -> tuple[Optional[LocalMjpegServer], int]:
    if preferred_port <= 0:
        return None, 0
    for port in (preferred_port, preferred_port + 1):
        try:
            return LocalMjpegServer(port), port
        except OSError:
            continue
    return None, 0


def run_interactive_calibration(args: argparse.Namespace) -> int:
    source = int(args.source) if str(args.source).strip().isdigit() else args.source
    cap = cv2.VideoCapture(source)
    if not cap.isOpened():
        print(f'[calib] ERROR: cannot open video source: {args.source}', flush=True)
        return 1

    preview, preview_port = _start_preview_server(args.mjpeg_port)
    if preview is not None:
        print(
            f'[calib] Live preview: http://127.0.0.1:{preview_port}/mjpeg '
            f'(tunnel: ssh -N -L {preview_port}:127.0.0.1:{preview_port} raisa@192.168.200.52)',
            flush=True,
        )

    print(
        f'[calib] Show {args.cols}x{args.rows} inner-corner checkerboard '
        f'(square={args.square_m:.4f}m). Need {args.samples} distinct views...',
        flush=True,
    )

    pattern = (args.cols, args.rows)
    cb_flags = (
        cv2.CALIB_CB_ADAPTIVE_THRESH
        | cv2.CALIB_CB_NORMALIZE_IMAGE
        | cv2.CALIB_CB_FAST_CHECK
    )
    subpix_criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

    accepted: list[np.ndarray] = []
    image_size: Optional[tuple[int, int]] = None
    last_capture_ts = 0.0
    hint = f'Show {args.cols}x{args.rows} checkerboard'

    try:
        while len(accepted) < args.samples:
            ok, frame = cap.read()
            if not ok or frame is None:
                time.sleep(0.05)
                continue

            upright = cv2.flip(frame, 1) if args.mirrored else frame
            h_px, w_px = upright.shape[:2]
            image_size = (w_px, h_px)
            gray = cv2.cvtColor(upright, cv2.COLOR_BGR2GRAY)

            found, corners = cv2.findChessboardCorners(gray, pattern, cb_flags)
            now = time.monotonic()

            if found:
                refined = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), subpix_criteria)
                if (now - last_capture_ts) >= args.cooldown and _is_novel_view(refined, accepted, w_px):
                    accepted.append(refined)
                    last_capture_ts = now
                    hint = 'CAPTURED! Move/tilt board to a new position'
                    print(f'[calib] Captured {len(accepted)}/{args.samples}', flush=True)
                else:
                    hint = 'Board detected - move/tilt for next sample'

            if preview is not None and preview.has_clients:
                vis = upright.copy()
                if found:
                    cv2.drawChessboardCorners(vis, pattern, refined, found)
                cv2.putText(
                    vis,
                    f'CALIB {len(accepted)}/{args.samples}: {hint}',
                    (16, 32),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    (0, 255, 0) if found else (0, 165, 255),
                    2,
                )
                ok_jpg, jpg = cv2.imencode('.jpg', vis, [cv2.IMWRITE_JPEG_QUALITY, 80])
                if ok_jpg:
                    preview.push_jpeg(jpg.tobytes())
    except KeyboardInterrupt:
        print('\n[calib] Interrupted by user.', flush=True)
        return 1
    finally:
        cap.release()
        if preview is not None:
            preview.close()

    assert image_size is not None
    print('[calib] Solving camera intrinsics...', flush=True)
    calib = calibrate_from_corners(accepted, image_size, args.cols, args.rows, args.square_m)
    out_path = save_calibration_yaml(
        args.output, calib, args.cols, args.rows, args.square_m, len(accepted)
    )
    print(
        f'[calib] DONE! RMS reprojection error = {calib.reproj_error_px:.3f} px\n'
        f'[calib] fx={calib.K[0,0]:.2f}, fy={calib.K[1,1]:.2f}, '
        f'cx={calib.K[0,2]:.2f}, cy={calib.K[1,2]:.2f}\n'
        f'[calib] Saved to: {out_path}',
        flush=True,
    )
    return 0


def main() -> None:
    parser = argparse.ArgumentParser(
        description='Headless checkerboard camera calibration for RAISA vision (solvePnP).'
    )
    parser.add_argument('--cols', type=int, default=9, help='Inner corners horizontally (default: 9)')
    parser.add_argument('--rows', type=int, default=6, help='Inner corners vertically (default: 6)')
    parser.add_argument(
        '--square-m',
        type=float,
        default=0.025,
        help='Checkerboard square size in meters (default: 0.025 = 2.5cm)',
    )
    parser.add_argument('--samples', type=int, default=15, help='Number of views to capture (default: 15)')
    parser.add_argument('--cooldown', type=float, default=1.2, help='Seconds between captures (default: 1.2)')
    parser.add_argument(
        '--source',
        default='http://127.0.0.1:8090/mjpeg',
        help='Video source URL or device index',
    )
    parser.add_argument(
        '--no-mirrored',
        dest='mirrored',
        action='store_false',
        help='Disable un-mirroring (use if reading raw /dev/video0 directly)',
    )
    parser.set_defaults(mirrored=True)
    parser.add_argument('--output', default=DEFAULT_CALIB_PATH, help='Output calibration YAML path')
    parser.add_argument('--mjpeg-port', type=int, default=8091, help='Local MJPEG preview port (0=off)')
    raise SystemExit(run_interactive_calibration(parser.parse_args()))


if __name__ == '__main__':
    main()
