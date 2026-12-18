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
- `centeringFace(node, rate, face, timeout, hold)`: turn until a face is centred, approach to `servo.target_dist` (1.0 m), hold.
  Range = lidar at the face bearing when it agrees with the face-size range, else the face size. `face.servo_mode: goal` (default)
  is look-and-move with nav goals; `cmd_vel` is continuous but disabled unless `face.allow_cmd_vel: true` (never tested on the real base).
- The mission sequence is plain code in `main()` (waypoint 0, face, waypoint 1, waypoint 2); the waypoint arrays are indexed by waypoint number
  and checked at start (a wrong config aborts before anything moves). The shipped waypoints are placeholders from the mock room.
- Vision input: topic `vision/faces` (std_msgs/String JSON, see `vision_.hpp`). Nothing publishes it on the real robot yet:
  an adapter from raisa-vision still has to be written once its output format is known.
- Run on the robot: `script/control_start.sh` (loads the mission, waits), then `script/mission_start.sh --yes`;
  `script/mission_stop.sh` stops it and cancels the goal at any time. With `mission.autostart: false` (default) nothing moves before that.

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
