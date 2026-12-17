#include "control_.hpp"
#include <cmath>

bool waitForPose(const std::shared_ptr<RaisaController>&node, rclcpp::Rate &rate, float timeout) {
    double t0 = node->now().seconds();
    while (rclcpp::ok() && !node->havePose()) {
        if (timeout > 0 && node->now().seconds() - t0 > timeout) return false;
        RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 3000, "Wait reeman/pose (is reeman_bridge running and the base reachable?)...");
        rclcpp::spin_some(node);
        rate.sleep();
    }
    return node->havePose();
}

bool waitForStart(const std::shared_ptr<RaisaController>&node, rclcpp::Rate &rate) {
    node->clearStartRequest();
    while (rclcpp::ok() && !node->isStartRequested()) {
        node->publishState("WAITING for /mission/start");
        RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 5000, "Mission loaded, waiting for /mission/start (script/mission_start.sh --yes)");
        rclcpp::spin_some(node);
        node->clearStopRequest();
        rate.sleep();
    }
    node->clearStartRequest();
    return rclcpp::ok();
}

void stopRobot(const std::shared_ptr<RaisaController>&node) {
    node->publishCancel();
    node->publishVelocity(0.0, 0.0);
}

void say(const std::shared_ptr<RaisaController>&node, const std::string &text) {
    RCLCPP_INFO(node->get_logger(), "SAY: %s", text.c_str());
    node->publishSay(text);
}

void wait(const std::shared_ptr<RaisaController>&node, rclcpp::Rate &rate, float seconds) {
    double t0 = node->now().seconds();
    while (rclcpp::ok() && node->now().seconds() - t0 < seconds) {
        node->publishState("WAIT");
        rclcpp::spin_some(node);
        if (node->isStopRequested()) return;
        rate.sleep();
    }
}

std::string waitForButton(const std::shared_ptr<RaisaController>&node, rclcpp::Rate &rate, const std::vector<std::string> &accept, double timeout,
                          const std::function<void(double)> &tick) {
    node->clearButtons();
    const double t0 = node->now().seconds();
    while (rclcpp::ok()) {
        rclcpp::spin_some(node);
        if (node->isStopRequested()) return "cancel";
        while (auto b = node->popButton()) {
            if (*b == "cancel") return "cancel";
            for (const auto &a : accept) if (*b == a) return *b;
        }
        const double left = timeout > 0 ? timeout - (node->now().seconds() - t0) : -1.0;
        if (timeout > 0 && left <= 0) return "";
        if (tick) tick(left);
        rate.sleep();
    }
    return "";
}

bool moveTo(const std::shared_ptr<RaisaController>&node, rclcpp::Rate &rate, float x, float y, float z, const NavMonitorParams &nav,
            const std::function<void(const NavStatus&)> &tick) {
    RCLCPP_INFO(node->get_logger(), "moveTo (%.2f, %.2f) heading %.2f", x, y, z);

    // 0) do not publish before reeman_bridge is matched: an early goal is lost silently
    const double t_wait = node->now().seconds();
    while (rclcpp::ok() && !node->isBridgeConnected()) {
        rclcpp::spin_some(node);
        if (node->now().seconds() - t_wait > nav.start_timeout) {
            RCLCPP_ERROR(node->get_logger(), "moveTo: reeman_bridge not found after %.0f s (is it running, and is ROS_DOMAIN_ID the same as the bridge's, 42 by default?)", nav.start_timeout);
            return false;
        }
        rate.sleep();
    }
    // the pose is needed to tell "already there" from "has to move"; none means the bridge cannot reach the base
    while (rclcpp::ok() && !node->havePose()) {
        rclcpp::spin_some(node);
        if (node->now().seconds() - t_wait > nav.start_timeout) {
            RCLCPP_ERROR(node->get_logger(), "moveTo: no pose from reeman_bridge (is the base reachable? see run/reeman_bridge.log)");
            return false;
        }
        rate.sleep();
    }
    // already there (within 0.15 m and 0.2 rad): the base never goes through a "moving" state for such a goal
    if (node->havePose()) {
        const geometry_msgs::msg::PoseStamped p = node->getCurrentPose();
        if (std::hypot(p.pose.position.x - x, p.pose.position.y - y) < 0.15 && std::fabs(wrapAngle(node->getCurrentYaw() - z)) < 0.2) {
            RCLCPP_INFO(node->get_logger(), "moveTo: already at (%.2f, %.2f)", x, y);
            return true;
        }
    }

    node->resetGoalAck();
    node->publishGoal(x, y, z);
    double t_send = node->now().seconds();

    // 1) the bridge's safety gate answers "sent" or "rejected: why"
    while (rclcpp::ok() && !node->isGoalSent()) {
        rclcpp::spin_some(node);
        if (!node->getGoalRejected().empty()) {
            RCLCPP_ERROR(node->get_logger(), "moveTo: goal %s", node->getGoalRejected().c_str());
            return false;
        }
        if (node->isStopRequested()) { stopRobot(node); return false; }
        if (node->now().seconds() - t_send > nav.start_timeout) {
            RCLCPP_ERROR(node->get_logger(), "moveTo: no acknowledgement from reeman_bridge");
            return false;
        }
        rate.sleep();
    }

    // 2) follow the base's navigation status until it arrives
    NavMonitor monitor(nav);
    monitor.begin(node->now().seconds());
    while (rclcpp::ok()) {
        rclcpp::spin_some(node);
        if (node->isStopRequested()) { RCLCPP_WARN(node->get_logger(), "moveTo: stop requested"); stopRobot(node); return false; }
        NavStatus s = node->getNavStatus();
        monitor.onStatus(s.res, s.reason, s.dist);
        std::string why;
        switch (monitor.step(node->now().seconds(), why)) {
            case NavEvent::ARRIVED:
                RCLCPP_INFO(node->get_logger(), "moveTo: arrived (%.2f, %.2f)", x, y);
                return true;
            case NavEvent::FAILED:
                RCLCPP_ERROR(node->get_logger(), "moveTo: %s", why.c_str());
                node->publishCancel();
                return false;
            default: break;
        }
        node->publishState("MOVE dist=" + std::to_string(s.dist).substr(0, 4) + "m");
        if (tick) tick(s);
        rate.sleep();
    }
    node->publishCancel();
    return false;
}

bool centeringFace(const std::shared_ptr<RaisaController>&node, rclcpp::Rate &rate, const FaceParams &fp, float timeout, float hold_time,
                   const std::function<void()> &tick) {
    const bool use_vf = fp.source == "vision_face";
    RCLCPP_INFO(node->get_logger(), "centeringFace: source=%s, hold %.1f s, timeout %.0f s", fp.source.c_str(), hold_time, timeout);
    FaceServo servo(fp.servo);
    int locked_id = -1;
    bool goal_active = false;
    double last_goal_t = -1e9, engaged_since = -1.0;
    const double t0 = node->now().seconds();

    // vision_face (autonomous) drives by itself whenever it is not paused, so it is only un-paused in here and paused on every exit
    struct PauseOnExit {
        const std::shared_ptr<RaisaController> &n; bool on;
        ~PauseOnExit() { if (on) for (int i = 0; i < 3; i++) n->publishVisionPause(true); }
    } pause_on_exit{node, use_vf};
    std::string last_mode;
    bool vf_dist_set = false;
    double vf_servo_target = fp.servo.target_dist;

    while (rclcpp::ok()) {
        rclcpp::spin_some(node);
        if (tick) tick();
        const double now = node->now().seconds();
        if (node->isStopRequested()) { RCLCPP_WARN(node->get_logger(), "centeringFace: stop requested"); stopRobot(node); return false; }
        if (now - t0 > timeout) {
            RCLCPP_ERROR(node->get_logger(), "centeringFace: no face engaged in %.0f s", timeout);
            stopRobot(node);
            return false;
        }

        // ---- vision_face: un-pause, and if it drives itself just watch it ----
        VisionFaceData vf;
        bool vf_drives = false;
        if (use_vf) {
            node->publishVisionPause(false);
            vf = node->getVisionFace();
            vf_drives = visionFaceDrives(vf, fp.vf_state_fresh_s);
            const std::string mode = !vf.have_state || vf.state_age > fp.vf_state_fresh_s ? "no vision_face/state (is vision_face running?)"
                                   : vf_drives ? "vision_face drives (autonomous)" : "vision_face pose-only, servoing here";
            if (mode != last_mode) { RCLCPP_INFO(node->get_logger(), "centeringFace: %s", mode.c_str()); last_mode = mode; }
        }
        if (vf_drives) {
            // done = centred horizontally AND at the distance, both measured from the face pose / error (not the state string)
            if (visionFaceCentered(vf, fp.center_tol_deg, fp.dist_tol_m, fp.accept_closer, fp.vf_pose_fresh_s, fp.vf_state_fresh_s)) {
                if (engaged_since < 0) {
                    engaged_since = now;
                    RCLCPP_INFO(node->get_logger(), "centeringFace: centred (%.1f deg) and at distance (%.2f m, %+.0f cm from face_dist)",
                        bearingOfPose(vf.x, vf.z) * RAD2DEG, vf.z, vf.dist_err * 100.0);
                }
                if (now - engaged_since >= hold_time) {
                    RCLCPP_INFO(node->get_logger(), "CENTERING SUCCES !!");
                    node->publishState("CENTERING SUCCES");
                    return true;
                }
            } else engaged_since = -1.0;
            node->publishState("FACE " + vf.state);
            rate.sleep();
            continue;
        }

        // ---- sensing: face bearing from the camera, range fused with the lidar ----
        const FaceFrame frame = node->getFaceFrame();
        const Face *f = (!use_vf && node->getFaceAge() < fp.face_fresh_s) ? pickTarget(frame, locked_id, fp.min_conf, frame.img_w, fp.camera) : nullptr;
        const bool vf_face = use_vf && vf.detected && vf.pose_age < fp.vf_pose_fresh_s && vf.z > 0.05;
        const bool pose_ok = node->havePose();
        const Vec2 pos = {node->getCurrentPose().pose.position.x, node->getCurrentPose().pose.position.y};
        const double yaw = node->getCurrentYaw();
        const std::vector<Vec2> laser = node->getLaserPoints();

        ServoInput in;
        in.t = now;
        if (vf_face) {
            // pose-only: align to the same distance vision_face is configured for (face_dist = z - error.z), not a separate default
            if (vf.have_err && vf.err_age < fp.vf_state_fresh_s && !vf_dist_set) {
                ServoParams sp = fp.servo;
                sp.target_dist = vf.z - vf.dist_err;
                servo = FaceServo(sp);
                vf_servo_target = sp.target_dist;
                vf_dist_set = true;
                RCLCPP_INFO(node->get_logger(), "centeringFace: pose-only, aligning to vision_face's face_dist = %.2f m", sp.target_dist);
            }
            in.face = true;
            in.bearing = bearingOfPose(vf.x, vf.z);
            in.range_valid = true;
            in.range = vf.z;                                    // solvePnP depth with the calibrated camera
        } else if (f) {
            locked_id = f->id;
            in.face = true;
            in.bearing = faceBearing(*f, frame.img_w, fp.camera);
            double rl = -1.0;
            if (fp.use_lidar_range && pose_ok && !laser.empty()) rl = rangeAtBearing(laser, pos, yaw, in.bearing, fp.range_tol_deg * DEG2RAD);
            const double r = fuseRange(rl, faceRange(*f, frame.img_w, fp.camera), fp.range_rel_tol, fp.range_abs_tol);
            in.range_valid = r > 0;
            in.range = r;
        }
        if (pose_ok && !laser.empty()) in.free_ahead = freeAhead(laser, pos, yaw, fp.cone_deg * DEG2RAD);

        const ServoOutput o = servo.step(in);

        // ---- actuation ----
        if (fp.servo_mode == "cmd_vel") {
            if (fp.allow_cmd_vel) node->publishVelocity(o.vx, o.vth);
            else node->publishVelocity(0.0, 0.0);               // refused: cmd_vel servoing was not enabled
        } else if (o.phase == ServoPhase::ALIGN || o.phase == ServoPhase::APPROACH) {
            // look-and-move: a goal at the same spot turned towards the face, or a short step towards it
            if (pose_ok && now - last_goal_t >= fp.goal_period) {
                const double gyaw = wrapAngle(yaw + o.bearing);
                if (o.phase == ServoPhase::ALIGN) {
                    if (std::fabs(o.bearing) > fp.min_goal_turn_deg * DEG2RAD) {
                        node->publishGoal(pos.x, pos.y, gyaw);
                        goal_active = true; last_goal_t = now;
                    }
                } else {
                    const double step = std::fmin(o.range - vf_servo_target, fp.max_goal_step);
                    if (step > 0.05) {
                        node->publishGoal(pos.x + step * std::cos(gyaw), pos.y + step * std::sin(gyaw), gyaw);
                        goal_active = true; last_goal_t = now;
                    }
                }
            }
        } else if (goal_active) {                               // engaged / lost / searching: stop chasing the last goal
            node->publishCancel();
            goal_active = false;
        }

        // ---- engaged for hold_time? ----
        if (o.phase == ServoPhase::ENGAGED) {
            if (engaged_since < 0) { engaged_since = now; RCLCPP_INFO(node->get_logger(), "centeringFace: engaged at %.2f m", o.range); }
            if (now - engaged_since >= hold_time) {
                if (fp.servo_mode == "cmd_vel") node->publishVelocity(0.0, 0.0);
                RCLCPP_INFO(node->get_logger(), "CENTERING SUCCES !!");
                node->publishState("CENTERING SUCCES");
                return true;
            }
        } else engaged_since = -1.0;

        static const char *names[] = {"SEARCH", "ALIGN", "APPROACH", "ENGAGED", "LOST"};
        node->publishState(std::string("FACE ") + names[static_cast<int>(o.phase)]);
        rate.sleep();
    }
    stopRobot(node);
    return false;
}
