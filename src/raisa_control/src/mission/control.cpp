#include "control_.hpp"
#include "math_.hpp"
#include "nav_monitor_.hpp"
#include "raisa_controller_.hpp"
#include <string>
#include <vector>
#include <algorithm>
#define RATE 10.0

// ---- mission parameters (config/config.yaml, group mission.*) ----
// waypoints: index = waypoint number (see config), map frame, yaw in rad
std::vector<double> wp_x;
std::vector<double> wp_y;
std::vector<double> wp_yaw;
bool autostart;
bool loop_mission;
std::string on_fail;
float engage_hold_s;
float face_timeout_s;
float wait_time;

NavMonitorParams nav;
FaceParams face;

static void declareParams(const std::shared_ptr<RaisaController>&node) {
    node->declare_parameter<bool>("mission.autostart", false);
    node->declare_parameter<bool>("mission.loop", false);
    node->declare_parameter<std::string>("mission.on_fail", "abort");
    node->declare_parameter<std::vector<double>>("mission.wp_x", std::vector<double>{0.0});
    node->declare_parameter<std::vector<double>>("mission.wp_y", std::vector<double>{0.0});
    node->declare_parameter<std::vector<double>>("mission.wp_yaw", std::vector<double>{0.0});
    node->declare_parameter<float>("mission.engage_hold_s", 3.0);
    node->declare_parameter<float>("mission.face_timeout_s", 30.0);
    node->declare_parameter<float>("mission.wait_time", 2.0);
    node->declare_parameter<double>("nav.arrive_dist", 0.6);
    node->declare_parameter<double>("nav.start_timeout_s", 8.0);
    node->declare_parameter<double>("nav.goal_timeout_s", 300.0);
    node->declare_parameter<std::string>("face.source", "vision_face");
    node->declare_parameter<double>("face.vf_state_fresh_s", 1.0);
    node->declare_parameter<double>("face.vf_pose_fresh_s", 0.5);
    node->declare_parameter<double>("face.center_tol_deg", 5.0);
    node->declare_parameter<double>("face.dist_tol_m", 0.08);
    node->declare_parameter<bool>("face.accept_closer", true);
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

static void getParams(const std::shared_ptr<RaisaController>&node) {
    node->get_parameter("mission.autostart", autostart);
    node->get_parameter("mission.loop", loop_mission);
    node->get_parameter("mission.on_fail", on_fail);
    node->get_parameter("mission.wp_x", wp_x);
    node->get_parameter("mission.wp_y", wp_y);
    node->get_parameter("mission.wp_yaw", wp_yaw);
    node->get_parameter("mission.engage_hold_s", engage_hold_s);
    node->get_parameter("mission.face_timeout_s", face_timeout_s);
    node->get_parameter("mission.wait_time", wait_time);
    node->get_parameter("nav.arrive_dist", nav.arrive_dist);
    node->get_parameter("nav.start_timeout_s", nav.start_timeout);
    node->get_parameter("nav.goal_timeout_s", nav.goal_timeout);
    node->get_parameter("face.source", face.source);
    node->get_parameter("face.vf_state_fresh_s", face.vf_state_fresh_s);
    node->get_parameter("face.vf_pose_fresh_s", face.vf_pose_fresh_s);
    node->get_parameter("face.center_tol_deg", face.center_tol_deg);
    node->get_parameter("face.dist_tol_m", face.dist_tol_m);
    node->get_parameter("face.accept_closer", face.accept_closer);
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
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::Rate rate(RATE);
    auto node = std::make_shared<RaisaController>();

    declareParams(node);
    getParams(node);

    RCLCPP_INFO(node->get_logger(), "=== RAISA MISSION: patrol + face engagement ===");
    for (size_t i = 0; i < wp_x.size() && i < wp_y.size(); i++) {
        RCLCPP_INFO(node->get_logger(), "WAYPOINT %zu  : x=%.2f y=%.2f yaw=%.2f", i, wp_x[i], wp_y[i], i < wp_yaw.size() ? wp_yaw[i] : 0.0);
    }
    RCLCPP_INFO(node->get_logger(), "FACE        : mode=%s target %.1f m, hold %.1f s, timeout %.0f s", face.servo_mode.c_str(), face.servo.target_dist, engage_hold_s, face_timeout_s);

    size_t wp_needed = 3;   // this mission uses waypoints 0, 1 and 2
    if (wp_x.size() != wp_y.size() || wp_x.size() != wp_yaw.size() || wp_x.size() < wp_needed) {
        RCLCPP_ERROR(node->get_logger(), "=========== WAYPOINTS: wp_x has %zu, wp_y %zu, wp_yaw %zu, the mission needs %zu -> ABORT (robot not moved) ===========",
            wp_x.size(), wp_y.size(), wp_yaw.size(), wp_needed);
        rclcpp::shutdown();
        return 1;
    }
    if (face.source != "vision_face" && face.source != "faces") {
        RCLCPP_ERROR(node->get_logger(), "face.source must be vision_face or faces (is '%s') -> ABORT", face.source.c_str());
        rclcpp::shutdown();
        return 1;
    }
    if (face.servo_mode != "goal" && face.servo_mode != "cmd_vel") {
        RCLCPP_ERROR(node->get_logger(), "face.servo_mode must be goal or cmd_vel (is '%s') -> ABORT", face.servo_mode.c_str());
        rclcpp::shutdown();
        return 1;
    }

    waitForPose(node, rate, 0);
    // vision_face (autonomous) would drive toward any face during moveTo(): keep it paused until centeringFace() asks for it
    if (face.source == "vision_face") for (int i = 0; i < 5; i++) { node->publishVisionPause(true); rclcpp::spin_some(node); rate.sleep(); }
    if (!autostart) waitForStart(node, rate);
    RCLCPP_INFO(node->get_logger(), "=== MISSION START ===");

    // a failed step aborts the mission (on_fail: abort) or is skipped (on_fail: skip)
    auto step = [&](bool ok, const char *name) -> bool {
        if (ok) return true;
        RCLCPP_ERROR(node->get_logger(), "step '%s' FAILED", name);
        if (on_fail == "skip" && !node->isStopRequested()) return true;
        stopRobot(node);
        node->publishState("FAILED " + std::string(name));
        return false;
    };

    do {
        say(node, "starting patrol");

        if (!step(moveTo(node, rate, wp_x[0], wp_y[0], wp_yaw[0], nav), "moveTo waypoint 0")) { rclcpp::shutdown(); return 1; }

        // somebody near waypoint 0? turn to the face, approach to 1.0 m and talk
        if (!step(centeringFace(node, rate, face, face_timeout_s, engage_hold_s), "centeringFace")) { rclcpp::shutdown(); return 1; }
        say(node, "hello, can I help you?");
        wait(node, rate, wait_time);

        if (!step(moveTo(node, rate, wp_x[1], wp_y[1], wp_yaw[1], nav), "moveTo waypoint 1")) { rclcpp::shutdown(); return 1; }
        if (!step(moveTo(node, rate, wp_x[2], wp_y[2], wp_yaw[2], nav), "moveTo waypoint 2")) { rclcpp::shutdown(); return 1; }
    } while (loop_mission && rclcpp::ok());

    stopRobot(node);
    node->publishState("DONE");
    RCLCPP_INFO(node->get_logger(), "=== MISSION DONE ===");
    rclcpp::shutdown();
    return 0;
}
