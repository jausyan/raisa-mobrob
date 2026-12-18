#include "control_.hpp"
#include "fusion_.hpp"
#include "gesture_.hpp"
#include "math_.hpp"
#include "nav_monitor_.hpp"
#include "raisa_controller_.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <unordered_map>
#include <vector>

#define RATE 10.0

struct GestureMissionParams {
    bool autostart{false};
    double fresh_s{1.0};
    double cooldown_s{0.5};
    bool require_release{false};

    double turn_threshold_deg{5.0};
    double stop_dist_m{0.85};
    double move_margin_m{0.15};
    double max_step_m{3.5};
    double max_lidar_range_m{8.0};
    double fallback_step_m{1.0};
    double lidar_tol_deg{15.0};
    bool use_centering_face{true};
    bool centering_only_if_detected{true};
    double face_timeout_s{5.0};
    double engage_hold_s{1.5};

    double home_x{0.0};
    double home_y{0.0};
    double home_yaw{0.0};

    NavMonitorParams nav;
    FaceParams face;
    std::unordered_map<std::string, std::string> actions;
};

static GestureMissionParams loadParams(const std::shared_ptr<RaisaController> &node) {
    GestureMissionParams p;
    p.autostart = node->declare_parameter<bool>("mission.autostart", false);
    p.home_x = node->declare_parameter<double>("mission.home_x", 0.0);
    p.home_y = node->declare_parameter<double>("mission.home_y", 0.0);
    p.home_yaw = node->declare_parameter<double>("mission.home_yaw", 0.0);

    p.fresh_s = node->declare_parameter<double>("gesture.fresh_s", 1.0);
    p.cooldown_s = node->declare_parameter<double>("gesture.cooldown_s", 0.5);
    p.require_release = node->declare_parameter<bool>("gesture.require_release", false);

    p.turn_threshold_deg = node->declare_parameter<double>("approach.turn_threshold_deg", 5.0);
    p.stop_dist_m = node->declare_parameter<double>("approach.stop_dist_m", 0.85);
    p.move_margin_m = node->declare_parameter<double>("approach.move_margin_m", 0.15);
    p.max_step_m = node->declare_parameter<double>("approach.max_step_m", 3.5);
    p.max_lidar_range_m = node->declare_parameter<double>("approach.max_lidar_range_m", 8.0);
    p.fallback_step_m = node->declare_parameter<double>("approach.fallback_step_m", 1.0);
    p.lidar_tol_deg = node->declare_parameter<double>("approach.lidar_tol_deg", 15.0);
    p.use_centering_face = node->declare_parameter<bool>("approach.use_centering_face", true);
    p.centering_only_if_detected = node->declare_parameter<bool>("approach.centering_only_if_detected", true);
    p.face_timeout_s = node->declare_parameter<double>("approach.face_timeout_s", 5.0);
    p.engage_hold_s = node->declare_parameter<double>("approach.engage_hold_s", 1.5);

    p.nav.arrive_dist = node->declare_parameter<double>("nav.arrive_dist", 0.6);
    p.nav.start_timeout = node->declare_parameter<double>("nav.start_timeout_s", 8.0);
    p.nav.goal_timeout = node->declare_parameter<double>("nav.goal_timeout_s", 300.0);

    p.face.source = node->declare_parameter<std::string>("face.source", "vision_face");
    p.face.vf_state_fresh_s = node->declare_parameter<double>("face.vf_state_fresh_s", 1.0);
    p.face.vf_pose_fresh_s = node->declare_parameter<double>("face.vf_pose_fresh_s", 0.5);
    p.face.servo_mode = node->declare_parameter<std::string>("face.servo_mode", "goal");
    p.face.allow_cmd_vel = node->declare_parameter<bool>("face.allow_cmd_vel", false);
    p.face.servo.target_dist = p.stop_dist_m;

    p.actions["open_palm"] = node->declare_parameter<std::string>("actions.open_palm", "approach");
    p.actions["fist"] = node->declare_parameter<std::string>("actions.fist", "stop");
    p.actions["point"] = node->declare_parameter<std::string>("actions.point", "none");
    p.actions["victory"] = node->declare_parameter<std::string>("actions.victory", "none");
    return p;
}

static bool taskApproachPerson(const std::shared_ptr<RaisaController> &node,
                               rclcpp::Rate &rate,
                               const GestureState &gs,
                               const GestureMissionParams &p) {
    if (!node->havePose()) {
        RCLCPP_WARN(node->get_logger(), "approach: no robot pose available");
        return false;
    }
    const geometry_msgs::msg::PoseStamped pose = node->getCurrentPose();
    const Vec2 pos{pose.pose.position.x, pose.pose.position.y};
    const double yaw = node->getCurrentYaw();
    const double target_yaw = wrapAngle(yaw + gs.bearing_rad);

    const std::vector<Vec2> laser = node->getLaserPoints();
    const double rl = (!laser.empty())
        ? rangeAtBearing(laser, pos, yaw, gs.bearing_rad, p.lidar_tol_deg * DEG2RAD, 0.3, p.max_lidar_range_m)
        : -1.0;

    double step = 0.0;
    if (rl > p.stop_dist_m + p.move_margin_m) {
        step = std::min(rl - p.stop_dist_m, p.max_step_m);
    } else if (rl < 0.0 && p.fallback_step_m > 0.0) {
        // Person is beyond max_lidar_range_m or missed the scan beam: step cautiously if space ahead is clear.
        const double free_dir = (!laser.empty())
            ? rangeAtBearing(laser, pos, yaw, gs.bearing_rad, p.lidar_tol_deg * DEG2RAD, 0.3, p.stop_dist_m + p.fallback_step_m + 0.3)
            : p.max_lidar_range_m;
        if (free_dir < 0.0 || free_dir > p.stop_dist_m + 0.5) {
            step = std::min(p.fallback_step_m, p.max_step_m);
        }
    }

    RCLCPP_INFO(node->get_logger(),
        "TASK approach (gesture='%s'): bearing=%.1f deg, lidar_range=%.2f m, step=%.2f m",
        gs.gesture.c_str(), gs.bearing_rad * RAD2DEG, rl, step);

    if (step > 0.12 || std::fabs(gs.bearing_rad) > p.turn_threshold_deg * DEG2RAD) {
        const double gx = pos.x + step * std::cos(target_yaw);
        const double gy = pos.y + step * std::sin(target_yaw);
        node->publishState("APPROACH_MOVE");
        if (!moveTo(node, rate, static_cast<float>(gx), static_cast<float>(gy),
                    static_cast<float>(target_yaw), p.nav)) {
            RCLCPP_WARN(node->get_logger(), "approach: moveTo did not complete");
            return false;
        }
    }

    if (node->isStopRequested()) return false;

    const VisionFaceData vf = node->getVisionFace();
    const bool vf_running = p.use_centering_face && p.face.source == "vision_face" &&
                            vf.have_state && vf.state_age < p.face.vf_state_fresh_s;
    const bool vf_ready = vf_running && (!p.centering_only_if_detected || vf.detected);
    if (vf_ready) {
        RCLCPP_INFO(node->get_logger(), "approach: refining alignment with vision_face");
        centeringFace(node, rate, p.face, static_cast<float>(p.face_timeout_s),
                      static_cast<float>(p.engage_hold_s));
    } else if (vf_running) {
        RCLCPP_INFO(node->get_logger(),
            "approach: arrived by gesture+lidar (face not visible at distance, skipping centeringFace wait)");
    }

    stopRobot(node);
    node->publishSay("Halo, ada yang bisa dibantu?");
    return true;
}

static void dispatchAction(const std::shared_ptr<RaisaController> &node,
                           rclcpp::Rate &rate,
                           const std::string &action,
                           const GestureState &gs,
                           const GestureMissionParams &p) {
    if (action == "approach") {
        taskApproachPerson(node, rate, gs, p);
    } else if (action == "stop") {
        RCLCPP_INFO(node->get_logger(), "TASK stop (gesture='%s')", gs.gesture.c_str());
        stopRobot(node);
        node->publishState("GESTURE_STOP");
    } else if (action == "home") {
        RCLCPP_INFO(node->get_logger(), "TASK home (%.2f, %.2f)", p.home_x, p.home_y);
        node->publishState("GOING_HOME");
        moveTo(node, rate, static_cast<float>(p.home_x), static_cast<float>(p.home_y),
               static_cast<float>(p.home_yaw), p.nav);
    } else {
        RCLCPP_DEBUG(node->get_logger(), "Gesture '%s' mapped to '%s' (ignored)",
                     gs.gesture.c_str(), action.c_str());
    }
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::Rate rate(RATE);
    auto node = std::make_shared<RaisaController>();
    const GestureMissionParams params = loadParams(node);

    // Keep vision_face paused while standing by for gestures.
    if (params.face.source == "vision_face") {
        for (int i = 0; i < 5; i++) {
            node->publishVisionPause(true);
            rclcpp::spin_some(node);
            rate.sleep();
        }
    }

    if (!waitForPose(node, rate, 30.0f)) {
        RCLCPP_ERROR(node->get_logger(), "gesture_mission: no pose from reeman_bridge");
        rclcpp::shutdown();
        return 1;
    }

    if (!params.autostart) {
        RCLCPP_INFO(node->get_logger(),
            "gesture_mission loaded; waiting for /mission/start (script/mission_start.sh --yes)");
        if (!waitForStart(node, rate)) {
            rclcpp::shutdown();
            return 0;
        }
    }

    GestureTrigger trigger(params.cooldown_s, params.require_release);
    RCLCPP_INFO(node->get_logger(), "gesture_mission ARMED: waiting for gestures on vision/gesture...");

    while (rclcpp::ok()) {
        rclcpp::spin_some(node);
        if (node->isStopRequested()) {
            RCLCPP_WARN(node->get_logger(), "gesture_mission: /mission/stop received, returning to standby wait");
            stopRobot(node);
            node->clearStopRequest();
            trigger.reset();
            if (!params.autostart && !waitForStart(node, rate)) break;
            continue;
        }

        const double now_s = node->now().seconds();
        const GestureState gs = node->getGestureState();
        const double age_s = node->getGestureAge();
        const std::string fired = trigger.step(gs, age_s, params.fresh_s, now_s);

        if (!fired.empty()) {
            const std::string action = resolveGestureAction(fired, params.actions);
            if (action != "none") {
                dispatchAction(node, rate, action, gs, params);
                trigger.markDone(node->now().seconds());
            }
        }

        node->publishState("GESTURE_WAIT");
        rate.sleep();
    }

    stopRobot(node);
    rclcpp::shutdown();
    return 0;
}

