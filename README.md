# raisa-mobrob

ROS 2 Humble workspace for the RAISA robot on a **Reeman** differential base.

The Reeman base owns SLAM, localisation, path planning, obstacle avoidance, and the hardware e-stop. ROS 2 supervises the base over HTTP (`REEMAN_URL`, default `http://192.168.200.76`) and runs face tracking, hand-gesture triggering, person detection, and the visitor web panel on the onboard NUC.

## Packages

| Package | Stack | Role |
|---|---|---|
| `reeman_bridge` | C++ (`ament_cmake`) | HTTP-to-ROS bridge (`reeman_bridge_node`), RViz waypoint queue (`rviz_waypoints_node`), waypoint runner, social speed supervisor, `mock_reeman.py`. |
| `raisa_control` | C++ (`ament_cmake`) | Interactive mission executor (`mission_server` for `guide`, `delivery`, `help`), static mission (`control`), and gesture approach (`gesture_mission`). |
| `vision_face` | C++ (`ament_cmake`) | Haar cascade face tracking, `solvePnP` depth, `FastServo`/`FaceServo` alignment (`base_turn`/`base_move` or `cmd_vel`), LiDAR guard, nav gate, `/vision/order`, and hand trigger state machine. |
| `vision_hand` | Python (`ament_python`) | MediaPipe Hands + `models/hand_model.npz` (`NumpyForest`) classifying `Batu`, `Gunting`, `Kertas` on `vision_face/hand_frame` -> `vision_face/hand`. |
| `vision_person` | Python (`ament_python`) | Camera (MediaPipe Pose + FaceDetection) + `reeman/laser_points` fusion (`person_fusion_node`) -> `person_front/{detected,state,pose,markers,debug_image}`. |
| `raisa_web` | Python (`ament_python`) | Local HTTP server (`127.0.0.1:8300`) for admin control (`/`), visitor kiosk (`/kiosk`), live `person_front` MJPEG stream (`/api/person_video`), and Chrome kiosk window management. |
| `raisa_vision` | Python (`ament_python`) | Standalone vision/audio utilities (`gesture_node`, `face_pose_node`, `speech_node`, `calibrate_camera`) for `/opt/raisa/vision/service.py` `/events` or direct V4L2. |
| `raisa_social_nav` | CMake / Nav2 | Gazebo/TurtleBot3 + Nav2 simulation playground. Not used on the physical robot. |

## Safety & Coordination Rules

- **Single base writer:** Only one program may command the Reeman base at a time. Stop `raisa-agent` patrols before starting ROS missions (`raisa_web` checks `http://127.0.0.1:8080/api/patrol` and blocks starts while a patrol is active).
- **Bridge safety gate:** `reeman_bridge` refuses goals if the e-stop is pressed (`emergencyButton: 0`), the base is not in navigation mode (`mode != 2`), or the target falls outside/on occupied/unknown map cells.
- **Vision/navigation gate:** `vision_gate_.hpp` inside `vision_face` holds face servoing without sending stop commands while a `goal_pose` is active (released 1 s after `reeman/nav_status` finishes), while `vision_face/command` receives `PAUSE`/`HOLD`, or while `vision_face/pause` is `true`.
- **No blind reverse:** The base has no rear LiDAR. Missions and face servoing never drive backwards (`accept_closer: true` in `raisa_control`).
- **ROS domains:** Robot nodes run on `ROS_DOMAIN_ID=42`; PC-side RViz/tools connect on `ROS_DOMAIN_ID=43` through Zenoh (`zenoh/robot.json5`, `zenoh/local.json5`).

## Quick Start (On the Robot)

All helper scripts source `script/env.sh` (puts `/usr/bin` first to avoid venv Python collisions, sets `ROS_DOMAIN_ID=42`, stores PIDs and logs in `run/`).

```bash
# 1. Reeman HTTP bridge + RViz waypoint helper + Zenoh bridge
script/zenoh_start.sh

# 2. Person front fusion (Camera + LiDAR)
script/person_start.sh

# 3. Hand classifier + Face tracker (pose-only by default; add --autonomous --yes to drive)
script/hand_start.sh
script/vision_face_start.sh --autonomous --yes -p start_mode:=PAUSE

# 4. Web panel + mission_server + kiosk window
script/web_start.sh --kiosk
```

Check status or stop any component:

```bash
script/status.sh                  # bridge processes, base version, mode, map, pose, battery, e-stop
script/person_start.sh --status   # or --stop
script/hand_start.sh --status     # or --stop
script/vision_face_start.sh --status   # --pause | --resume | --stop
script/web_start.sh --status      # or --stop
script/zenoh_stop.sh
```

Open the admin panel from your PC over SSH port forwarding:

```bash
ssh -L 8300:127.0.0.1:8300 raisa@<robot-ip>
# Admin: http://127.0.0.1:8300/
# Kiosk: http://127.0.0.1:8300/kiosk
```

To expose `raisa_web` beyond localhost (`--bind 0.0.0.0`), `--pin <PIN>` is mandatory (`script/web_start.sh` refuses network bind without a PIN).

## Build & Test

Build the robot stack:

```bash
script/build.sh
```

`script/build.sh` runs `colcon build --packages-select reeman_bridge raisa_control vision_face vision_hand vision_person raisa_web`. Add package names or colcon flags as arguments if needed.

Run unit and module tests:

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
python3 -m pytest -v src/vision_person/test src/vision_hand/test src/raisa_vision/test src/raisa_web/test
ctest --test-dir build/reeman_bridge --output-on-failure
ctest --test-dir build/vision_face --output-on-failure
ctest --test-dir build/raisa_control --output-on-failure --timeout 180
```

Note: `raisa_control`'s `test_missions` suite runs simulated timeouts exceeding CTest's 60 s default; pass `--timeout 180`. On the robot, `3` tests in `src/vision_hand/test/test_classifier.py` skip when the original `.pkl` training dataset is absent (only the exported `models/hand_model.npz` is deployed).

Offline end-to-end checks (isolated `ROS_DOMAIN_ID`):

```bash
script/test_vision_modes.sh   # vision_face + hand_node mode switching and trigger
script/test_help_e2e.sh       # help mission flow without hardware
```

## Subsystems

### `reeman_bridge`
- `reeman_bridge_node`: polls base HTTP endpoints and exposes ROS topics/commands (`/reeman/pose`, `/reeman/laser_points`, `/reeman/map`, `/reeman/nav_status`, `goal_pose`, `base_turn`, `base_move`, `cmd_vel`).
- `rviz_waypoints_node` / `waypoint_runner_node`: queues RViz **Publish Point** + **2D Goal Pose** goals.
- `social_supervisor_node`: LiDAR blob tracking (`PeopleTracker`, `SocialPolicy`) to throttle `/cmd/max_speed` near moving people.
- Local simulation without hardware:
  ```bash
  ros2 launch reeman_bridge bringup.launch.py mock:=true
  ```

### `raisa_control` (`mission_server`)
- Listens on `mission/command` (JSON) from `raisa_web` and publishes kiosk UI state on `mission/ui` and prompts on `speech/say`.
- **Guide:** optionally approaches a person at start, waits for `MULAI`, navigates via `moveTo()`, announces arrival, optionally returns home.
- **Delivery:** navigates to `sender`, waits for `KIRIM` (120 s timeout), navigates to `receiver`, waits for `SELESAI`, optionally returns home.
- **Help:** sends `RAISA-GO:VISION-HAND` to `/vision/order`, waits for `vision_face/trigger` (`HAND:Kertas`), switches to `VISION-FACE` to align to the visitor, then displays the kiosk menu (`Antar Barang` / `Antar Saya ke Tujuan`).
- `BATAL` on the kiosk or `/mission/stop` cancels the active goal, pauses `vision_face`, and halts the base.

### `vision_face` & `vision_hand`
- **Camera input:** `raisa-vision` (`/opt/raisa/vision/service.py`) owns `/dev/video0` and serves a horizontally mirrored `960x540` stream at `http://127.0.0.1:8090/mjpeg`. `vision_face` flips frames back when `mirrored: true` before Haar detection.
- **Base motion (`FastServo`, default `servo_drive: base_cmd`):** sends discrete `base_turn` (deg) and `base_move` (cm) goals to the Reeman base. Because the base starts 0.3–0.9 s late and overshoots consistently (`+3.2° @0.2`, `+9.1° @0.5`, `+21° @1.0` for turns; `+3.4 cm @0.1`, `+7.3 cm @0.2` for moves, measured 2026-12-16), `FastServo` subtracts calibrated overshoot and waits (`busy_min_s: 1.3`, `stationaryAt()`) before re-measuring.
- **Vision orders (`/vision/order`):** accepts `RAISA-GO:VISION-FACE`, `RAISA-GO:VISION-HAND`, `RAISA-GO:VISION-PAUSE` (or `MISSION-DONE`), `RAISA-GO`, and `VISION:FACE|HAND|PAUSE`.
- **Hand trigger:** in `HAND` mode, `vision_face` publishes JPEGs to `vision_face/hand_frame`; `vision_hand/hand_node` predicts `Batu` / `Gunting` / `Kertas`; `HandTrigger` fires `vision_face/trigger = HAND:Kertas` after `confidence >= 0.8` held for `0.7 s` (`max_gap_s: 0.3`, `cooldown_s: 3.0`).

### `vision_person`
- Subscribes to `http://127.0.0.1:8090/mjpeg` (un-mirrored when `mirrored: true`), `reeman/laser_points`, `reeman/pose`, and `vision_face/hand`.
- Runs MediaPipe Pose (`model_complexity=0`) + FaceDetection (`model_selection=1`), projects camera horizontal bearings using `config/cam_calib.yaml` intrinsics (`fx=712.97`, `cx=499.38` at `960x540`), clusters front LiDAR points (`cluster_radius_m=0.18`, fallback foreground slice near walls), and applies `DetectionHysteresis` (`confirm_frames=2`, `hold_s=0.45`).
- Renders `person_front/debug_image` (with projected LiDAR dots, cone lines, top-down radar inset, and on-demand hand landmarks) only while a subscriber (such as `raisa_web`'s `/api/person_video`) is connected.

### `raisa_web`
- Serves admin UI (`/`), visitor kiosk (`/kiosk` with CE ITS and ITS branding), state/map/waypoint APIs (`/api/state`, `/api/map.png`, `/api/waypoints`), and live fusion video (`/api/person_video`).
- Waypoints persist in `~/.local/share/raisa_web/waypoints.json`.
- Every `POST` requires `X-Raisa-Web: 1` and a same-host `Origin`; admin mutations require localhost or `X-Pin`.
- With `kiosk_enabled: true`, opens an isolated Chrome window (`--user-data-dir=/tmp/raisa-kiosk-ui`) when a mission leaves `IDLE` and closes only its own process group after returning to `IDLE`.

## Remote PC Operations (Zenoh + RViz + GStreamer)

```bash
# Terminal 1 (PC): SSH tunnel + Zenoh + RViz on ROS_DOMAIN_ID=43
script/local_up.sh

# Terminal 2 (PC): check robot state or run mapping/teleop
script/remote.sh status
script/remote.sh mapping_start --yes
script/remote.sh teleop
script/remote.sh mapping_save --yes

# Stream camera over UDP RTP/JPEG to PC
script/gst_host.sh --start
```

## Hardware & Calibration Notes

- **Verified base firmware (`RSNF1-v4.0.12_08`):** `/reeman/pose`, `/reeman/laser`, `/reeman/position`, and `/reeman/map` operate in metres and radians. Map PNG (`778x808 @ 0.05 m`) uses unknown `(135,204,207)`, free `(228,235,250)`, occupied `(17,23,37)` with top-down rows. `/reeman/nav_status` and `/reeman/global_plan` return HTTP 500 when idle (handled as idle by `reeman_bridge`).
- **Camera calibration:** C922 at `960x540` (`config/cam_calib.yaml`), 10x7 checkerboard, 20 samples, `0.57 px` reprojection error.
- **Known detection caveats:**
  - `vision_face` uses Haar frontal cascades + fixed `0.15 m` box `solvePnP` (no LiDAR range fusion), so angled faces or sudden box size changes cause depth jitter.
  - `vision_hand` (`models/hand_model.npz`) uses wrist-relative coordinates without rotation normalization (`Kertas` tilted >30–45° drops confidence or flips to `Gunting`), and `vision_hand` (`mirror: true` on pre-mirrored `hand_frame`) vs `vision_person` (`hand_mirror: true` on un-mirrored `work_frame`) pass opposite handedness to the model.
  - `vision_person` defaults `camera_offset_*` and `camera_yaw_offset_deg` to `0.0`, matches camera bboxes to the nearest LiDAR cluster without checking height/range consistency, and allows matched clusters just outside `±front_cone_deg` when bbox edges overlap the cone.
