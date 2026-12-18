import math

from vision_person.fusion import (
    CameraDetection,
    CameraIntrinsics,
    DetectionHysteresis,
    FusionParams,
    bearing_to_pixel,
    cluster_lidar_points,
    filter_front_points,
    fuse_detections,
    map_to_robot,
    merge_camera_detections,
    pixel_to_bearing,
    robot_to_map,
)


def test_map_robot_roundtrip():
    rx, ry, yaw = 2.0, -1.0, math.pi / 2.0  # facing +y
    # 1.5 m ahead, 0.5 m to the left -> in map: x = 2.0 - 0.5 = 1.5, y = -1.0 + 1.5 = 0.5
    xm, ym = robot_to_map(1.5, 0.5, rx, ry, yaw)
    assert math.isclose(xm, 1.5, abs_tol=1e-6)
    assert math.isclose(ym, 0.5, abs_tol=1e-6)
    pts = map_to_robot([(xm, ym), (float('nan'), 0.0)], rx, ry, yaw)
    assert len(pts) == 1
    assert math.isclose(pts[0][0], 1.5, abs_tol=1e-6)
    assert math.isclose(pts[0][1], 0.5, abs_tol=1e-6)


def test_bearing_pixel_sign_and_roundtrip():
    cam = CameraIntrinsics(calib_width=960, calib_height=540, fx=700.0, cx=480.0)
    # u=280 is left of center -> positive bearing (+ = left)
    b_left = pixel_to_bearing(280.0, 960, cam)
    assert b_left > 0.0
    assert math.isclose(bearing_to_pixel(b_left, 960, cam), 280.0, abs_tol=1e-5)
    # u=680 is right of center -> negative bearing
    b_right = pixel_to_bearing(680.0, 960, cam)
    assert b_right < 0.0
    assert math.isclose(bearing_to_pixel(b_right, 960, cam), 680.0, abs_tol=1e-5)


def test_merge_overlapping_pose_and_face():
    dets = [
        CameraDetection(0.40, 0.15, 0.60, 0.85, 0.85, source="pose"),
        CameraDetection(0.44, 0.18, 0.56, 0.45, 0.92, source="face"),
        CameraDetection(0.10, 0.20, 0.22, 0.70, 0.80, source="face"),
    ]
    merged = merge_camera_detections(dets)
    assert len(merged) == 2
    assert merged[0].source == "pose+face"
    assert math.isclose(merged[0].conf, 0.92)
    assert merged[1].source == "face"


def test_cluster_lidar_separates_person_and_wall():
    cam = CameraIntrinsics()
    params = FusionParams()
    pts_robot = [
        # person at 1.4 m straight ahead
        (1.40, -0.05), (1.38, 0.02), (1.42, 0.08),
        # another object at 2.8 m to the left
        (2.70, 0.90), (2.75, 0.96),
    ]
    front = filter_front_points(pts_robot, params, cam)
    clusters = cluster_lidar_points(front, params.cluster_radius_m, params.min_cluster_points)
    assert len(clusters) == 2
    assert math.isclose(clusters[0].min_range_m, math.hypot(1.38, 0.02), abs_tol=1e-4)


def test_fuse_person_in_front_confirmed():
    cam = CameraIntrinsics(calib_width=960, calib_height=540, fx=700.0, cx=480.0)
    params = FusionParams(front_cone_deg=35.0, min_range_m=0.25, max_range_m=4.0, require_both=True)
    # Person centered in image (u in [410, 550])
    cam_dets = [CameraDetection(410.0 / 960.0, 0.2, 550.0 / 960.0, 0.9, 0.90, source="pose")]
    pts_robot = [(1.50, -0.08), (1.48, 0.00), (1.51, 0.09), (1.53, 0.14)]
    out = fuse_detections(cam_dets, 960, pts_robot, (1.0, 2.0, 0.0), cam, params)
    assert out.detected_raw is True
    assert out.camera_person is True
    assert out.lidar_in_front is True
    assert len(out.persons) == 1
    assert 1.45 <= out.persons[0].distance_m <= 1.55
    assert abs(out.persons[0].bearing_deg) < 5.0
    assert out.persons[0].x_map is not None and out.persons[0].x_map > 2.4


def test_fuse_rejects_wall_without_camera_and_poster_without_lidar():
    cam = CameraIntrinsics(calib_width=960, calib_height=540, fx=700.0, cx=480.0)
    params = FusionParams(require_both=True)
    # Wall ahead, no camera person
    wall_pts = [(1.5, y * 0.1) for y in range(-5, 6)]
    out_wall = fuse_detections([], 960, wall_pts, None, cam, params)
    assert out_wall.detected_raw is False
    assert out_wall.lidar_in_front is True
    assert out_wall.camera_person is False

    # Camera person centered, but LiDAR has NO points at that bearing (only far right outside bbox)
    cam_dets = [CameraDetection(0.45, 0.2, 0.55, 0.8, 0.88, source="pose")]
    far_right = [(2.0, -1.3), (2.0, -1.35), (2.0, -1.4)]
    out_no_lidar = fuse_detections(cam_dets, 960, far_right, None, cam, params)
    assert out_no_lidar.detected_raw is False
    assert out_no_lidar.camera_person is True


def test_fuse_foreground_slice_person_near_wall():
    cam = CameraIntrinsics(calib_width=960, calib_height=540, fx=700.0, cx=480.0)
    params = FusionParams(require_both=True, max_cluster_width_m=1.10)
    # Person standing at 1.2 m right in front of a 2.5 m wide wall connected by side clutter
    pts = [(2.5, y * 0.12) for y in range(-12, 13)]  # wide wall > 2.8m
    pts += [(1.20, -0.04), (1.18, 0.03), (1.22, 0.10)]
    cam_dets = [CameraDetection(0.43, 0.2, 0.57, 0.85, 0.86, source="pose")]
    out = fuse_detections(cam_dets, 960, pts, None, cam, params)
    assert out.detected_raw is True
    assert out.persons[0].distance_m < 1.30


def test_hysteresis_filters_single_frame_glitch_and_holds_brief_drop():
    h = DetectionHysteresis(confirm_frames=2, hold_s=0.4)
    assert h.step(True, 1.0) is False     # 1st hit: not yet confirmed
    assert h.step(False, 1.1) is False    # glitch resets
    assert h.step(True, 1.2) is False
    assert h.step(True, 1.3) is True      # 2nd consecutive hit: confirmed
    assert h.step(False, 1.5) is True     # within 0.4s hold
    assert h.step(False, 1.8) is False    # expired
