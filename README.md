# raisa-control

ROS 2 Humble (C++) workspace for the RAISA robot on a **Reeman** chassis.

| package | purpose |
|---|---|
| `reeman_bridge` | **Main stack.** HTTP bridge to the Reeman base + `waypoint_runner` + (phase 2) `social_supervisor`. Includes `mock_reeman.py`. |
| `raisa_social_nav` | Gazebo/TurtleBot3 + Nav2 playground for the social-nav idea. Not used on the robot. |

Architecture: **the Reeman host owns SLAM, localisation, planning, obstacle avoidance and e-stop**. ROS 2 supervises it
over HTTP (`/cmd/nav_name`, `/cmd/nav`, `/cmd/cancel_goal`, `/cmd/max_speed`, ...). We do *not* run Nav2/slam_toolbox on the
Reeman base; they remain available for the TurtleBot sim.

## Code layout (same convention as ~/robotX and ~/krti)

```
src/reeman_bridge/
  include/   flat headers, name_.hpp          utils/   implementations, name_.cpp
    math_      heading / angle / Vec2           http_         libcurl JSON client
    codec_     base64 + PNG decode              reeman_       ReemanApi: every endpoint, typed results
    map_       PNG map -> OccupancyGrid, goal gate (checkGoalOnMap)
    markers_   RViz markers                     social_       blob detection, PeopleTracker, SocialPolicy
    nav_monitor_    started / arrived / failed from nav_status
    waypoint_queue_ RViz click queue and headings
  src/bridge/reeman_bridge_node.cpp           ROS <-> Reeman HTTP wiring only
  src/mission/{rviz_waypoints,waypoint_runner,social_supervisor}_node.cpp
  test/      gtest for codec, map, social, nav_monitor, waypoint_queue  (colcon test)
```
Everything in `utils/` is built once into `reeman_bridge_lib` and linked into each node. Endpoint paths and JSON
shapes live only in `reeman_.cpp`; decisions (gate, arrival, social policy) have no ROS or HTTP in them, so they
are unit-tested.

## Mission control: `raisa_control` (moveTo / centeringFace)

Same layout as `~/robotX/src/control` and `~/krti/KRTI_2026/src/control`:
```
src/raisa_control/
  include/raisa_controller_.hpp   class RaisaController (node): all publishers, subscribers, latest data, get/publish functions
  src/testing/raisa_controller.cpp   its implementation                       (like drone_controller.cpp)
  include/control_.hpp            declarations + doc comments of the control functions
  utils/control_.cpp              moveTo, centeringFace, wait, say, stopRobot, waitForPose, waitForStart
  include/ + utils/               vision_ (face JSON, bearing, face-size range) | fusion_ (lidar range, free space, fuseRange) | servo_ (pure controller)
  src/mission/control.cpp         the mission: parameters, then the sequence in main()
  config/config.yaml              waypoints (mission.wp_x/y/yaw), step limits, servo gains     launch/control.launch.py
  test/                           gtest for vision_, fusion_, servo_
```
- `moveTo(node, rate, x, y, z, nav)`: go to a point in the map frame (z = final heading, rad) and wait for arrival. The goal goes through
  reeman_bridge, so its safety gate applies. Returns false if refused / failed / timed out / `/mission/stop`.
- `centeringFace(node, rate, face, timeout, hold)`: engage a face. `face.source: vision_face` (default) reads `vision_face/pose`, `vision_face/detected`
  and `vision_face/state`:
  - vision_face autonomous (default): it aligns and approaches by itself (its `face_dist`); `centeringFace` only un-pauses it (`vision_face/pause`
    false), sends no drive command, and returns true once the state is `ON_TARGET` with a fresh face for `hold` seconds. It pauses vision_face again
    on every exit, and the mission pauses it at start, so it cannot drive during `moveTo`.
  - vision_face pose-only (`DETECTED` / `NO_FACE`): the pose (bearing = atan2(-x, z), range = z) feeds the servo in `face.*`/`servo.*`
    (`servo.target_dist` 1.0 m).
  - `face.source: faces` = the old raisa-vision pixel boxes on `vision/faces`.
  Range = lidar at the face bearing when it agrees with the face-size range, else the face size. `face.servo_mode: goal` (default)
  is look-and-move with nav goals; `cmd_vel` is continuous but disabled unless `face.allow_cmd_vel: true` (never tested on the real base).
- The mission sequence is plain code in `main()` (waypoint 0, face, waypoint 1, waypoint 2); the waypoint arrays are indexed by waypoint number
  and checked at start (a wrong config aborts before anything moves). The shipped waypoints are placeholders from the mock room.
- Vision input: topic `vision/faces` (std_msgs/String JSON, see `vision_.hpp`). Nothing publishes it on the real robot yet:
  an adapter from raisa-vision still has to be written once its output format is known.
- Run on the robot: `script/control_start.sh` (loads the mission, waits), then `script/mission_start.sh --yes`;
  `script/mission_stop.sh` stops it and cancels the goal at any time. With `mission.autostart: false` (default) nothing moves before that.

## Vision: `vision_face` (Haar face tracking, same layout as `vision_video` in ~/robotX)

C++ (ament_cmake) package, independent of `raisa_vision`. One node `vision_face_node` (class `VisionFaceNode`, like `VisionVideoNode`),
the pure logic in small modules, all of it unit-tested without ROS:
```
src/vision_face/
  src/vision_face.cpp            main
  include/vision_face_.hpp       node class          utils/vision_face_.cpp    input, loops, publishing, stream, record, window
  include/face_detector_.hpp     Haar cascade        utils/face_detector_.cpp
  include/face_tracker_.hpp      lock on the largest face, a second person cannot steal it
  include/face_pose_.hpp         cv::solvePnP on the box corners + calibration -> x, y, z (m), crosshair shift
  include/face_servo_.hpp        control law + lidar guard (pure)
  config/vision_config.yaml      every parameter: calibration of raisa_vision, autonomous, face_dist, gains, stream ...
  test/                          23 gtests (tracker, pose through the real calibration, servo closed loop, guard, detector)
```
- `autonomous: false` -> only publishes `vision_face/pose` (geometry_msgs/PoseStamped, camera optical frame, m; all zeros = no face, like
  vision_video), `vision_face/error` (Vector3Stamped: x lateral, y vertical, z = distance - face_dist), `vision_face/detected` (Bool),
  `vision_face/state` (String). No `cmd_vel`.
- `autonomous: true` (the config default) -> also publishes `cmd_vel`: X (lateral) is corrected by turning, Z by driving to `face_dist`
  (0.5 m). Y is only reported, a differential base cannot act on it. Lidar guard on (no fresh lidar = no forward motion), zero velocity
  on exit, `vision_face/pause` (Bool) stops it at once.
- **Why the alignment moves in steps** (measured on the robot, 2026-12-16): the Reeman base ignores the SIZE of a `/cmd/speed` turn
  command (0.03, 0.1 and 0.2 rad/s gave the same fixed-rate turn), starts ~0.5 s after the command and needs ~0.3 s to stop. A 0.1 s
  pulse does nothing; 0.2 s = 9 deg, 0.3 s = 11 deg, 0.5 s = 17 deg (rotation ~ 0.063 rad + 0.475 rad/s * pulse). A proportional
  controller wobbles forever on that, so the servo is step-and-settle: measure, ONE timed pulse (80% of the error), wait ~1 s until
  the base has stopped (base yaw), measure again. The face is anchored to the MAP, so the turn made since the picture is accounted for.
- **Fast tracking (`servo_drive: base_cmd`, default)**: the servo no longer sends `/cmd/speed`. It asks the base to do ONE smooth motion with its own
  `/cmd/turn` / `/cmd/move` (ROS topics `base_turn` / `base_move`, `geometry_msgs/Vector3Stamped`: x = degrees or cm, + = left / forward, 0 = stop;
  y = speed argument; `reeman_bridge` clamps to 60 deg / 30 cm per command and refuses while the e-stop is pressed). Measured: the base honours `speed`
  (peak ~2x), ramps by itself, starts 0.3-0.9 s late, and always overshoots by a repeatable amount (turn +3.2 deg @0.2, +9.1 @0.5, +21 @1.0;
  move +3.4 cm @0.1, +7.3 cm @0.2). `FastServo` (`fast_servo_.cpp`) subtracts that overshoot, uses speed 0.5 for turns above 12 deg (0.2 below) and 0.2 for
  moves above 30 cm (0.1 below), turns first and moves only when aligned, lidar-guarded, never backwards, max 25 cm per step; then waits (>= 1.3 s and
  base still) and measures again. `servo_drive: cmd_vel` brings back the older pulse / raw-speed code below.
- Older `cmd_vel` mode, forward approach (`servo_fwd_enabled`, on). `servo_fwd_mode: raw` (default) = plain proportional speed for the distance, vx = kp * error,
  continuous; the speed is cut at once on a stop, a guard block or the target. Turning stays pulse-based. `servo_fwd_mode: pulse` = timed forward
  steps, calibrated the same way as the turn: the base moves at ~0.63 m/s once started (0.5 s late), so
  distance = 0.63 m/s * pulse - 0.112 m (0.2 s = 1.4 cm, 0.3 s = 7.8 cm, 0.5 s = 20 cm; reverse mirrors it). Steps of up to ~17 cm, aimed
  at 80 % of the remaining distance, only when aligned and the lidar guard (hard stop 0.5 m) allows it. Reverse stays off (no rear lidar).
- Input: `input_mode: url | device | file | topic`. raisa-vision holds the camera, so the default is its MJPEG `http://127.0.0.1:8090/mjpeg`.
  A reader thread keeps only the newest frame. `mirrored: true` flips the image back (if the robot turns AWAY from a face, it is wrong).
- Stream (same parameters as vision_geo / vision_video): `enable_stream`, `stream_host` (receiver IP, default this PC 192.168.200.159),
  `stream_port`, `stream_width/height/fps`, `stream_bitrate_kbps`, `stream_codec`. `auto` tries the robotX H.264 pipeline
  (`appsrc ! videoconvert ! x264enc tune=zerolatency ! rtph264pay ! udpsink`) and falls back to JPEG RTP when `x264enc` is missing, as on the
  RAISA NUC (~2 Mbit/s at 640x480 @ 15 fps, received by `script/gst_host.sh`). H.264 needs an `rtph264depay ! avdec_h264` receiver.
- Also like vision_video: `record_video` (raw frames), `show_window`, `crosshair_offset_*_px`, `offset_*_m`, `stream_undistort`.
- A Haar box has no landmarks: solvePnP uses the face rectangle (`object_width_m` x `object_height_m`, 0.15 m), so there is no face yaw /
  pitch and the distance is as accurate as that width (tune it with one measured distance).
- Robot: `script/vision_face_start.sh` (pose only) | `--autonomous --yes` (drives) | `--pause` `--resume` `--stop` `--status`.

## Build
    export PATH=/usr/bin:$PATH          # only if a venv python (PlatformIO) shadows system python
    source /opt/ros/humble/setup.bash
    colcon build --packages-select reeman_bridge && source install/setup.bash

## Try without the robot
    ros2 launch reeman_bridge bringup.launch.py mock:=true
    ros2 launch reeman_bridge waypoints.launch.py waypoints:=A,B,C,dock dwell_s:=1.0

## Camera (GStreamer, RTP/JPEG over UDP)
    script/gst_host.sh --start        # PC: starts the stream on the robot (to this PC) and shows it; closing stops it
    # or separately:  script/remote.sh start_gst   (robot -> this PC, auto-detected)   then   script/gst_host.sh
    # options: start_gst.sh --host IP --port 5600 --source auto|vision|v4l2 --stop | --status ; gst_host.sh --save out.mkv
The C922 is owned by `raisa-vision`, so by default the stream re-uses its MJPEG (`127.0.0.1:8090/mjpeg`, 960x544 ~15 fps, ~0% CPU).
`--source v4l2` (direct, 1280x720@30, no re-encode) only works if raisa-vision is stopped.

## Full flow, driven from the PC  (robot side already runs `zenoh_start.sh`; check with `script/remote.sh status`)
    script/local_up.sh                       # terminal 1: SSH tunnel + zenoh + RViz (keep open)
    script/remote.sh status                  # terminal 2: base reachable? mode 2? e-stop released? who else is driving?
    # --- MAPPING (changes the base; --yes required) ---
    script/remote.sh mapping_start --yes     # base -> mapping mode (1)
    script/remote.sh teleop                  # drive slowly (or push the robot by hand); watch /reeman/map in RViz
    script/remote.sh mapping_save --yes      # save map, base -> navigation mode (2)
    # --- NAVIGATION: in RViz ---
    #   Publish Point (xN)  -> adds numbered waypoints
    #   2D Goal Pose        -> adds the last one and STARTS the run
    #   cancel:  ROS_DOMAIN_ID=43 ros2 topic pub --once /wp/cancel std_msgs/msg/Empty "{}"

## On the robot  (base URL is in /etc/raisa/robot.yaml -> reeman_base_url, currently http://192.168.77.166)
**Only one program may command the base.** `raisa-agent` is the single motion writer in the new stack; stop it first
(`./switch-to-legacy.sh` or `sudo systemctl stop raisa-agent`) or run only the read-only parts.

### 1. SLAM (mapping) -- same sequence ~/riman/io_reeman.cpp uses
    ros2 launch reeman_bridge bringup.launch.py base_url:=http://192.168.77.166
    ros2 service call /mapping/start std_srvs/srv/Trigger        # POST /cmd/set_mode {"mode":1}
    ros2 run teleop_twist_keyboard teleop_twist_keyboard         # drive slowly: /cmd_vel -> /cmd/speed (clamped 0.4 m/s)
    ros2 service call /mapping/save std_srvs/srv/Trigger         # POST /cmd/save_map, then set_mode {"mode":2}
`/reeman/mode` shows 1 (mapping) / 2 (navigation). Alternative: the Reeman web UI on the base.

### 2. Waypoints from RViz (this PC)
    ~/Documents/raisa-control/zenoh/robot_up.sh   # on the NUC (starts bridge + rviz_waypoints + zenoh, domain 42)
    ~/Documents/raisa-control/zenoh/local_up.sh   # on this PC: SSH tunnel -> zenoh (domain 43) -> RViz
In RViz: **Publish Point** adds a numbered waypoint to the queue; **2D Goal Pose** adds the last one (with heading) and starts
the run (alone = a single goal). Cancel: `ROS_DOMAIN_ID=43 ros2 topic pub --once /wp/cancel std_msgs/msg/Empty "{}"`.
Status: `/wp/state`, `/reeman/goal_status`. The bridge refuses a goal if the e-stop is pressed, the base is not in navigation mode,
or the goal is outside / near a wall / on unknown map space. Speed per goal = `nav_max_speed` (0.4 m/s).
Named waypoints defined on the Reeman UI still work: `/goto_waypoint`, `waypoints.launch.py`.

### 3. Phase 2 -- social layer
    ros2 launch reeman_bridge bringup.launch.py social:=true
Slows Reeman (`/cmd/max_speed`, floor 0.3), holds/cancels near moving people, resumes. See `config/params.yaml`.

## Verified vs. unverified (checked on the real base, firmware RSNF1-v4.0.12_08, read-only)
* **Verified:** `/reeman/pose`, `/reeman/laser`, `/reeman/position` (waypoints), `/reeman/map` are all in **metres**, `theta` in radians.
  Map: 778x808 @ 0.05 m, PNG colours unknown (135,204,207) / free (228,235,250) / occupied (17,23,37), row 0 = top
  (image flipped => robot and all 7 waypoints land on free cells). Firmware paths are `/reeman/...` (`/robot/...` = 404);
  `/reeman/nav_status` and `/reeman/global_plan` return HTTP 500 while no goal exists (bridge treats that as idle).
* Waypoints on the robot: `home`(delivery) `depan1..depan5` `lift`(delivery).
* **Not confirmed:** laser points did **not** line up with the saved map (0% within 15 cm, no clean rigid fit). Suspect the base is
  currently mis-localised (pose changed between two reads while the robot was supposedly still) -- re-localise on a known
  waypoint / check the Reeman web UI, then re-test. Do not trust laser->map overlay until this is resolved.
* **Safety:** `/reeman/base_encode` reported `emergencyButton: 0` = **E-STOP PRESSED** (0 = pressing, 1 = released). The robot will
  refuse to navigate until it is released.
* Not tested: `/cmd/speed` teleop, `/cmd/nav_name`, mapping mode. (All write to the base; need a go-ahead and `raisa-agent` stopped.)


## Web panel: guide + delivery (`raisa_web` + `mission_server`)

Start on the robot: `script/web_start.sh [--kiosk] [--pin 1234]` (stop: `--stop`, check: `--status`). Panel: `http://127.0.0.1:8300/`
(from your PC: `ssh -L 8300:127.0.0.1:8300 raisa@<robot>`, then open the same address).

- **Waypoints**: click the map (drag = heading) or "Use robot's current pose", give a name, save. They are listed, drawn on the map and stored in
  `~/.local/share/raisa_web/waypoints.json` (Reeman map frame).
- **Feature 1, guide**: pick a destination (and optionally where to go afterwards). The screen shows "Saya akan mengantar Anda, tekan MULAI",
  the robot then goes to the waypoint ("Silakan ikuti saya", distance left) and announces the arrival.
- **Feature 2, delivery**: pick sender, receiver (and optionally a home). The robot goes to the sender, the screen asks to put the item and press
  KIRIM (120 s, else it cancels and stays), it goes to the receiver, the screen asks to take the item and press SELESAI, then it returns home.
  BATAL on every screen cancels (goal cancelled, robot stops). A button only counts in its own stage.
- **Kiosk window** (`--kiosk` / `kiosk_enabled: true`): our own Chrome window (own profile `/tmp/raisa-kiosk-ui`, same place and size as the
  main kiosk) opens when a mission starts and closes when it is over. It does not touch the raisa-agent UI; it only covers it while it is open.
  Only the window this node started is ever closed.
- **Safety**: missions go through `moveTo` (the bridge's gate: e-stop, navigation mode, goal on free map). A mission is refused while another one
  runs, while the raisa-agent patrol runs (`/api/patrol` `running: true`), without a robot pose, or with an unknown waypoint.
  The panel listens on localhost only; admin actions (save/delete waypoints, start) work from localhost or with a PIN; every POST needs the
  `X-Raisa-Web: 1` header and a same-host `Origin`. The visitor buttons only work from localhost.
- Topics: `mission/command` (web to robot), `mission/button`, `mission/stop`, `mission/ui` (stage, text, buttons for the kiosk page).

## vision_face gate: the vision never fights the navigation

`vision_face` (autonomous) drives the base with its own turn/move commands, which breaks a navigation goal. The gate (`vision_gate_.hpp`) holds the vision, without sending any stop command, while:
- a goal is sent (`goal_pose`) until `reeman/nav_status` reports it finished, plus `nav_release_delay_s` (1 s); then the vision is released and does the last alignment on the face by itself;
- a text command is active on `vision_face/command`: `NAV-GO:VISION-PAUSE` / `UAV-GO:VISION-PAUSE` (anything with PAUSE or HOLD) holds, `NAV-DONE:VISION-RESUME` (RESUME, ACTIVATE, START) releases;
- `vision_face/pause` is true (the mission programs, as before).
State `PAUSED` is published while held; `vision_face/gate` says why (`NAV`, `COMMAND`, `PAUSE`, `OPEN`). Params: `nav_gate`, `nav_release_delay_s`, `nav_start_grace_s`, `nav_max_hold_s`, `nav_status_stale_s`, `goal_topic`, `nav_status_topic`. A lost status never freezes the vision (max hold 600 s, silent status 5 s).
Try it: `ros2 topic pub --once /vision_face/command std_msgs/msg/String "{data: 'NAV-GO:VISION-PAUSE'}"`.


## vision orders + hand trigger (vision_face / vision_hand)

Orders on `/vision/order` (std_msgs/String) in the vision_geo style of ~/robotX: trimmed, upper-cased, "starts with" matching.
`RAISA-GO:VISION-FACE` (face servoing, default), `RAISA-GO:VISION-HAND` (hand classifier only, never drives), `RAISA-GO:VISION-PAUSE` or
`MISSION-DONE` (frames not processed, output zeroed, state `PAUSED`), plain `RAISA-GO` (start from pause; ignored while running),
short aliases `VISION:FACE|HAND|PAUSE`. `ACK:`, unknown modes and other robots' orders (`UAV-GO...`) are not orders.
Outputs: `vision_face/mode` (latched), `vision_face/state` (`PAUSED`, `HAND_WAIT`, face states), `vision_face/trigger` (`HAND:Kertas`).

Hand trigger: in HAND mode vision_face publishes JPEG frames on `vision_face/hand_frame`; `vision_hand/hand_node` (MediaPipe landmarks + the
RandomForest in `~/Documents/project/handpose/hand_model.pkl`, classes Batu / Gunting / Kertas) answers with JSON on `vision_face/hand`;
class **Kertas** (confidence >= 0.8, held 0.7 s, gaps <= 0.3 s, 3 s cooldown) fires ONE trigger and vision_face switches to FACE
(`hand_trigger_to`). Parameters: `start_mode`, `order_topic`, `hand_target`, `hand_min_conf`, `hand_hold_s`, `hand_max_gap_s`, `hand_cooldown_s`, `hand_frame_hz`.
Tests: `build/vision_face/test_vision_order`, `test_hand_trigger`; `script/test_vision_modes.sh` (end to end, private ROS domain, real hand_node);
live webcam: `script/hand_live.sh [seconds] [/dev/videoN]` (pose-only, drives nothing).

## Help mission (raise a hand -> kiosk menu -> delivery / guide)

Panel (admin page) -> **START MISSION**: `mission_server` sends `RAISA-GO:VISION-HAND`; the kiosk shows "angkat tangan" and the robot stands still.
`vision_hand` classifies the hand; `Kertas` (open palm) held 0.7 s makes `vision_face` publish `vision_face/trigger` = `HAND:Kertas` and switch itself to FACE.
The mission then orders `RAISA-GO:VISION-FACE`, aligns to the person (stage APPROACH), shows the MENU (delivery / guide / cancel),
lets the visitor pick the waypoints on the kiosk (buttons `mode:delivery|guide`, `wp:<n>`), orders `RAISA-GO:VISION-PAUSE` and runs the normal delivery / guide.
**TERMINATE** (or BATAL on the kiosk) cancels at any stage: base stopped, vision paused. The command is `{"type":"help","waypoints":[...up to 12...]}` on `mission/command`.

Start order on the robot: `zenoh_start.sh` (bridge) -> `hand_start.sh` -> `vision_face_start.sh --autonomous --yes -p start_mode:=PAUSE` -> `web_start.sh --kiosk`.
Parameters (`interactive.*`): `vision_orders` (true), `help_wait_s` (600), `help_menu_s` (60). Local test without a robot: `script/test_help_e2e.sh`.
