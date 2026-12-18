// Mission sequence: visit 3 waypoints from config.yaml and run centeringFace() at each waypoint,
// publishing voice cues on /mission/say when passing a person or after engaging a face.
//   ros2 run raisa_control testing --ros-args --params-file <config.yaml>
// Safety: respects mission.autostart (false in config.yaml -> waits for /mission/start).
#include "control_.hpp"
#include "math_.hpp"
#include "nav_monitor_.hpp"
#include "raisa_controller_.hpp"
#include <cmath>
#include <string>
#include <vector>

static void declareParams(const std::shared_ptr<RaisaController> &node) {
    node->declare_parameter<bool>("mission.autostart", false);
    node->declare_parameter<bool>("mission.loop", false);
    node->declare_parameter<std::string>("mission.on_fail", "abort");
    node->declare_parameter<std::vector<double>>("mission.wp_x", std::vector<double>{0.0});
    node->declare_parameter<std::vector<double>>("mission.wp_y", std::vector<double>{0.0});
    node->declare_parameter<std::vector<double>>("mission.wp_yaw", std::vector<double>{0.0});
    node->declare_parameter<double>("mission.engage_hold_s", 3.0);
    node->declare_parameter<double>("mission.face_timeout_s", 30.0);
    node->declare_parameter<double>("mission.wait_time", 2.0);
    node->declare_parameter<double>("mission.passing_dist_m", 1.5);
    node->declare_parameter<double>("mission.passing_hold_s", 0.3);
    node->declare_parameter<double>("mission.passing_cooldown_s", 10.0);
    node->declare_parameter<double>("nav.arrive_dist", 0.6);
    node->declare_parameter<double>("nav.start_timeout_s", 8.0);
    node->declare_parameter<double>("nav.goal_timeout_s", 300.0);
    node->declare_parameter<std::string>("face.source", "vision_face");
    node->declare_parameter<double>("face.vf_state_fresh_s", 1.0);
    node->declare_parameter<double>("face.vf_pose_fresh_s", 0.5);
    node->declare_parameter<std::string>("face.servo_mode", "goal");
    node->declare_parameter<bool>("face.allow_cmd_vel", false);
    node->declare_parameter<double>("face.min_conf", 0.5);
    node->declare_parameter<double>("face.face_fresh_s", 0.5);
    node->declare_parameter<bool>("face.use_lidar_range", true);
    node->declare_parameter<double>("face.range_tol_deg", 6.0);
    node->declare_parameter<double>("face.range_rel_tol", 0.4);
    node->declare_parameter<double>("face.range_abs_tol", 0.5);
    node->declare_parameter<double>("face.cone_deg", 20.0);
    node->declare_parameter<double>("face.goal_period", 2.0);
    node->declare_parameter<double>("face.min_goal_turn_deg", 5.0);
    node->declare_parameter<double>("face.max_goal_step", 1.0);
    node->declare_parameter<double>("servo.kp_yaw", 1.2);
    node->declare_parameter<double>("servo.deadband_deg", 3.0);
    node->declare_parameter<double>("servo.max_vth", 0.35);
    node->declare_parameter<double>("servo.kp_dist", 0.5);
    node->declare_parameter<double>("servo.max_vx", 0.25);
    node->declare_parameter<double>("servo.target_dist", 1.0);
    node->declare_parameter<double>("servo.dist_tol", 0.1);
    node->declare_parameter<double>("servo.drive_cone_deg", 10.0);
    node->declare_parameter<double>("servo.min_free", 0.6);
    node->declare_parameter<double>("servo.lost_timeout", 0.5);
    node->declare_parameter<double>("servo.filter_alpha", 0.5);
    node->declare_parameter<double>("camera.hfov_deg", 70.0);
    node->declare_parameter<double>("camera.face_height_m", 0.22);
}

static void pauseVision(const std::shared_ptr<RaisaController> &node, rclcpp::Rate &rate, const FaceParams &face) {
    if (face.source != "vision_face") return;
    // Keep autonomous vision_face paused outside centeringFace() so it never competes with moveTo().
    for (int i = 0; i < 5 && rclcpp::ok(); ++i) {
        node->publishVisionPause(true);
        rclcpp::spin_some(node);
        rate.sleep();
    }
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::Rate rate(RATE);
    auto node = std::make_shared<RaisaController>();
    declareParams(node);

    bool autostart = false, loop_mission = false;
    std::string on_fail = "abort";
    std::vector<double> wp_x, wp_y, wp_yaw;
    double engage_hold_s = 3.0, face_timeout_s = 30.0, wait_time = 2.0;
    double passing_dist_m = 1.5, passing_hold_s = 0.3, passing_cooldown_s = 10.0;
    NavMonitorParams nav;
    FaceParams face;

    node->get_parameter("mission.autostart", autostart);
    node->get_parameter("mission.loop", loop_mission);
    node->get_parameter("mission.on_fail", on_fail);
    node->get_parameter("mission.wp_x", wp_x);
    node->get_parameter("mission.wp_y", wp_y);
    node->get_parameter("mission.wp_yaw", wp_yaw);
    node->get_parameter("mission.engage_hold_s", engage_hold_s);
    node->get_parameter("mission.face_timeout_s", face_timeout_s);
    node->get_parameter("mission.wait_time", wait_time);
    node->get_parameter("mission.passing_dist_m", passing_dist_m);
    node->get_parameter("mission.passing_hold_s", passing_hold_s);
    node->get_parameter("mission.passing_cooldown_s", passing_cooldown_s);
    node->get_parameter("nav.arrive_dist", nav.arrive_dist);
    node->get_parameter("nav.start_timeout_s", nav.start_timeout);
    node->get_parameter("nav.goal_timeout_s", nav.goal_timeout);
    node->get_parameter("face.source", face.source);
    node->get_parameter("face.vf_state_fresh_s", face.vf_state_fresh_s);
    node->get_parameter("face.vf_pose_fresh_s", face.vf_pose_fresh_s);
    node->get_parameter("face.servo_mode", face.servo_mode);
    node->get_parameter("face.allow_cmd_vel", face.allow_cmd_vel);
    node->get_parameter("face.min_conf", face.min_conf);
    node->get_parameter("face.face_fresh_s", face.face_fresh_s);
    node->get_parameter("face.use_lidar_range", face.use_lidar_range);
    node->get_parameter("face.range_tol_deg", face.range_tol_deg);
    node->get_parameter("face.range_rel_tol", face.range_rel_tol);
    node->get_parameter("face.range_abs_tol", face.range_abs_tol);
    node->get_parameter("face.cone_deg", face.cone_deg);
    node->get_parameter("face.goal_period", face.goal_period);
    node->get_parameter("face.min_goal_turn_deg", face.min_goal_turn_deg);
    node->get_parameter("face.max_goal_step", face.max_goal_step);
    node->get_parameter("servo.kp_yaw", face.servo.kp_yaw);
    node->get_parameter("servo.deadband_deg", face.servo.deadband_deg);
    node->get_parameter("servo.max_vth", face.servo.max_vth);
    node->get_parameter("servo.kp_dist", face.servo.kp_dist);
    node->get_parameter("servo.max_vx", face.servo.max_vx);
    node->get_parameter("servo.target_dist", face.servo.target_dist);
    node->get_parameter("servo.dist_tol", face.servo.dist_tol);
    node->get_parameter("servo.drive_cone_deg", face.servo.drive_cone_deg);
    node->get_parameter("servo.min_free", face.servo.min_free);
    node->get_parameter("servo.lost_timeout", face.servo.lost_timeout);
    node->get_parameter("servo.filter_alpha", face.servo.filter_alpha);
    node->get_parameter("camera.hfov_deg", face.camera.hfov_deg);
    node->get_parameter("camera.face_height_m", face.camera.face_height_m);

    constexpr size_t kNumWaypoints = 3;
    if (wp_x.size() < kNumWaypoints || wp_x.size() != wp_y.size() || wp_x.size() != wp_yaw.size()) {
        RCLCPP_ERROR(node->get_logger(),
                     "Need at least %zu matching waypoints in mission.wp_x / wp_y / wp_yaw (got %zu/%zu/%zu) -> ABORT",
                     kNumWaypoints, wp_x.size(), wp_y.size(), wp_yaw.size());
        rclcpp::shutdown();
        return 1;
    }

    RCLCPP_INFO(node->get_logger(),
                "mission loaded (3 waypoints, on_fail=%s, face_timeout=%.1fs, hold=%.1fs, wait=%.1fs, source=%s)",
                on_fail.c_str(), face_timeout_s, engage_hold_s, wait_time, face.source.c_str());
    for (size_t i = 0; i < kNumWaypoints; ++i) {
        RCLCPP_INFO(node->get_logger(), "  wp[%zu]: (%.2f, %.2f, yaw=%.2f)", i, wp_x[i], wp_y[i], wp_yaw[i]);
    }

    double near_since = -1.0;
    double last_passing_t = -1e9;
    const auto passingTick = [&](const NavStatus &) {
        if (face.source != "vision_face") return;
        const VisionFaceData vf = node->getVisionFace();
        const double now_s = node->now().seconds();
        const bool ahead = vf.detected && vf.pose_age < face.vf_pose_fresh_s &&
                           vf.z > 0.10 && vf.z <= passing_dist_m &&
                           std::fabs(bearingOfPose(vf.x, vf.z)) <= 25.0 * DEG2RAD;
        if (!ahead) {
            near_since = -1.0;
            return;
        }
        if (near_since < 0.0) near_since = now_s;
        if ((now_s - near_since) >= passing_hold_s && (now_s - last_passing_t) >= passing_cooldown_s) {
            say(node, "Permisi, saya mau lewat.");
            last_passing_t = now_s;
        }
    };

    pauseVision(node, rate, face);
    if (!autostart && !waitForStart(node, rate)) {
        stopRobot(node);
        rclcpp::shutdown();
        return 0;
    }

    bool ok = true;
    do {
        for (size_t i = 0; i < kNumWaypoints && rclcpp::ok(); ++i) {
            if (node->isStopRequested()) { ok = false; break; }

            RCLCPP_INFO(node->get_logger(), "=== STEP %zu/3: moveTo (%.2f, %.2f, %.2f) ===",
                        i + 1, wp_x[i], wp_y[i], wp_yaw[i]);
            near_since = -1.0;
            pauseVision(node, rate, face);
            if (!moveTo(node, rate, static_cast<float>(wp_x[i]), static_cast<float>(wp_y[i]),
                        static_cast<float>(wp_yaw[i]), nav, passingTick)) {
                if (node->isStopRequested() || on_fail != "skip") {
                    RCLCPP_ERROR(node->get_logger(), "step %zu moveTo failed -> ABORT", i + 1);
                    ok = false;
                    break;
                }
                RCLCPP_WARN(node->get_logger(), "step %zu moveTo failed -> SKIP", i + 1);
                continue;
            }

            if (node->isStopRequested()) { ok = false; break; }

            RCLCPP_INFO(node->get_logger(), "=== STEP %zu/3: centeringFace (timeout=%.1fs, hold=%.1fs) ===",
                        i + 1, face_timeout_s, engage_hold_s);
            if (centeringFace(node, rate, face, static_cast<float>(face_timeout_s),
                              static_cast<float>(engage_hold_s))) {
                say(node, "Halo, saya Raisa.");
            } else {
                if (node->isStopRequested() || on_fail != "skip") {
                    RCLCPP_ERROR(node->get_logger(), "step %zu centeringFace failed -> ABORT", i + 1);
                    ok = false;
                    break;
                }
                RCLCPP_WARN(node->get_logger(), "step %zu centeringFace failed -> SKIP", i + 1);
            }

            if (wait_time > 0.0 && rclcpp::ok() && !node->isStopRequested()) {
                wait(node, rate, static_cast<float>(wait_time));
            }
        }
    } while (loop_mission && ok && rclcpp::ok() && !node->isStopRequested());

    pauseVision(node, rate, face);
    stopRobot(node);
    node->publishState(ok ? "DONE" : "ABORTED");
    RCLCPP_INFO(node->get_logger(), "=== MISSION %s ===", ok ? "DONE" : "ABORTED");
    rclcpp::shutdown();
    return ok ? 0 : 1;
}
