/**
 * Interactive mission server: waits for a command from the web panel (package raisa_web) on mission/command and runs a guide or a
 * delivery with moveTo(), showing every stage on the kiosk page through mission/ui. One mission at a time; /mission/stop or the
 * BATAL button cancels it. The robot never moves on its own: it only reacts to a command from the web panel (which the operator sends).
 */
#include "missions_.hpp"
#include <string>

// face.* / servo.* / camera.* : the same keys and defaults as src/mission/control.cpp, so one config.yaml serves both programs
static void loadFaceParams(const std::shared_ptr<RaisaController> &node, FaceParams &f) {
    auto D = [&](const char *k, double &v) { node->declare_parameter<double>(k, v); node->get_parameter(k, v); };
    auto B = [&](const char *k, bool &v) { node->declare_parameter<bool>(k, v); node->get_parameter(k, v); };
    auto S = [&](const char *k, std::string &v) { node->declare_parameter<std::string>(k, v); node->get_parameter(k, v); };
    S("face.source", f.source); D("face.vf_state_fresh_s", f.vf_state_fresh_s); D("face.vf_pose_fresh_s", f.vf_pose_fresh_s);
    D("face.center_tol_deg", f.center_tol_deg); D("face.dist_tol_m", f.dist_tol_m); B("face.accept_closer", f.accept_closer);
    S("face.servo_mode", f.servo_mode); B("face.allow_cmd_vel", f.allow_cmd_vel); D("face.min_conf", f.min_conf);
    D("face.face_fresh_s", f.face_fresh_s); B("face.use_lidar_range", f.use_lidar_range); D("face.range_tol_deg", f.range_tol_deg);
    D("face.range_rel_tol", f.range_rel_tol); D("face.range_abs_tol", f.range_abs_tol); D("face.cone_deg", f.cone_deg);
    D("face.goal_period", f.goal_period); D("face.min_goal_turn_deg", f.min_goal_turn_deg); D("face.max_goal_step", f.max_goal_step);
    D("servo.kp_yaw", f.servo.kp_yaw); D("servo.deadband_deg", f.servo.deadband_deg); D("servo.max_vth", f.servo.max_vth);
    D("servo.kp_dist", f.servo.kp_dist); D("servo.max_vx", f.servo.max_vx); D("servo.target_dist", f.servo.target_dist);
    D("servo.dist_tol", f.servo.dist_tol); D("servo.drive_cone_deg", f.servo.drive_cone_deg); D("servo.min_free", f.servo.min_free);
    D("servo.lost_timeout", f.servo.lost_timeout); D("servo.filter_alpha", f.servo.filter_alpha);
    D("camera.hfov_deg", f.camera.hfov_deg); D("camera.face_height_m", f.camera.face_height_m);
}

static InteractiveParams loadParams(const std::shared_ptr<RaisaController> &node) {
    InteractiveParams p;
    node->declare_parameter<double>("nav.arrive_dist", p.nav.arrive_dist);
    node->declare_parameter<double>("nav.start_timeout_s", p.nav.start_timeout);
    node->declare_parameter<double>("nav.goal_timeout_s", p.nav.goal_timeout);
    node->declare_parameter<double>("interactive.wait_sender_s", p.wait_sender_s);
    node->declare_parameter<double>("interactive.wait_receiver_s", p.wait_receiver_s);
    node->declare_parameter<double>("interactive.wait_start_s", p.wait_start_s);
    node->declare_parameter<double>("interactive.arrived_hold_s", p.arrived_hold_s);
    node->declare_parameter<double>("interactive.result_hold_s", p.result_hold_s);
    node->get_parameter("nav.arrive_dist", p.nav.arrive_dist);
    node->get_parameter("nav.start_timeout_s", p.nav.start_timeout);
    node->get_parameter("nav.goal_timeout_s", p.nav.goal_timeout);
    node->get_parameter("interactive.wait_sender_s", p.wait_sender_s);
    node->get_parameter("interactive.wait_receiver_s", p.wait_receiver_s);
    node->get_parameter("interactive.wait_start_s", p.wait_start_s);
    node->get_parameter("interactive.arrived_hold_s", p.arrived_hold_s);
    node->get_parameter("interactive.result_hold_s", p.result_hold_s);
    node->declare_parameter<double>("interactive.vision_pause_confirm_s", p.vision_pause_confirm_s);
    node->get_parameter("interactive.vision_pause_confirm_s", p.vision_pause_confirm_s);
    node->declare_parameter<bool>("interactive.vision_orders", p.vision_orders);
    node->declare_parameter<double>("interactive.help_wait_s", p.help_wait_s);
    node->declare_parameter<double>("interactive.help_menu_s", p.help_menu_s);
    node->get_parameter("interactive.vision_orders", p.vision_orders);
    node->get_parameter("interactive.help_wait_s", p.help_wait_s);
    node->get_parameter("interactive.help_menu_s", p.help_menu_s);
    node->declare_parameter<bool>("interactive.approach_person", true);   // robot on the real base: vision_face is normally running
    node->declare_parameter<double>("interactive.approach_timeout_s", p.approach_timeout_s);
    node->declare_parameter<double>("interactive.approach_hold_s", p.approach_hold_s);
    node->declare_parameter<double>("interactive.approach_wait_vf_s", p.approach_wait_vf_s);
    node->get_parameter("interactive.approach_person", p.approach_person);
    node->get_parameter("interactive.approach_timeout_s", p.approach_timeout_s);
    node->get_parameter("interactive.approach_hold_s", p.approach_hold_s);
    node->get_parameter("interactive.approach_wait_vf_s", p.approach_wait_vf_s);
    loadFaceParams(node, p.face);
    return p;
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::Rate rate(10.0);
    auto node = std::make_shared<RaisaController>();
    const InteractiveParams p = loadParams(node);
    UiPublisher ui(node);
    RCLCPP_INFO(node->get_logger(), "mission_server: waiting for mission/command (delivery | guide) from the web panel");

    while (rclcpp::ok()) {
        rclcpp::spin_some(node);
        node->clearStopRequest();                                  // nothing runs: a stray /mission/stop must not cancel the next mission
        const auto text = node->popCommand();
        if (!text) {
            ui.set("IDLE", "", "", {});                            // heartbeat, the kiosk window manager treats a silent server as idle too
            for (int i = 0; i < 5 && rclcpp::ok(); i++) { rclcpp::spin_some(node); rate.sleep(); }
            continue;
        }
        MissionCommand c;
        std::string err;
        if (!parseMissionCommand(*text, c, err)) {
            RCLCPP_ERROR(node->get_logger(), "mission/command refused: %s", err.c_str());
            ui.set("FAILED", "Perintah tidak valid", err, {});
            showResult(node, rate, ui, MissionResult::FAILED, err, 4.0);
            continue;
        }
        node->clearStopRequest();
        RCLCPP_INFO(node->get_logger(), "=== %s START ===", c.type.c_str());
        node->publishState("MISSION " + c.type);
        const MissionResult r = c.type == "delivery" ? runDelivery(node, rate, ui, c, p) : c.type == "help" ? runHelp(node, rate, ui, c, p) : runGuide(node, rate, ui, c, p);
        RCLCPP_INFO(node->get_logger(), "=== %s %s ===", c.type.c_str(), r == MissionResult::DONE ? "DONE" : r == MissionResult::CANCELLED ? "CANCELLED" : "FAILED");
        for (int i = 0; i < 3; i++) { node->publishVisionPause(true); if (p.vision_orders) node->publishVisionOrder("RAISA-GO:VISION-PAUSE"); }   // a mission never leaves vision_face free to drive
        node->publishState(r == MissionResult::DONE ? "MISSION DONE" : r == MissionResult::CANCELLED ? "MISSION CANCELLED" : "MISSION FAILED");
        showResult(node, rate, ui, r, "", p.result_hold_s);
        node->clearButtons();
    }
    stopRobot(node);
    rclcpp::shutdown();
    return 0;
}
