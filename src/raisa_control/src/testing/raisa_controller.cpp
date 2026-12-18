/**
 * Node interface to reeman_bridge and vision, shared by every mission / test program.
 * See raisa_controller_.hpp for the idea (DroneController of robotX, same role).
 */

#include "raisa_controller_.hpp"
#include <nlohmann/json.hpp>

RaisaController::RaisaController() : Node("raisa_controller") {
    this->goal_pub = this->create_publisher<geometry_msgs::msg::PoseStamped>("goal_pose", 10);
    this->cancel_pub = this->create_publisher<std_msgs::msg::Empty>("cancel", 10);
    this->vel_pub = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    this->vf_pause_pub = this->create_publisher<std_msgs::msg::Bool>("vision_face/pause", 10);
    this->ui_pub = this->create_publisher<std_msgs::msg::String>("mission/ui", 10);
    this->say_pub = this->create_publisher<std_msgs::msg::String>("mission/say", 10);
    this->vision_order_pub = this->create_publisher<std_msgs::msg::String>("/vision/order", 10);
    this->state_pub = this->create_publisher<std_msgs::msg::String>("mission/state", 10);

    this->pose_sub = this->create_subscription<geometry_msgs::msg::PoseStamped>("reeman/pose", 10, std::bind(&RaisaController::pose_cb, this, std::placeholders::_1));
    this->laser_sub = this->create_subscription<sensor_msgs::msg::PointCloud2>("reeman/laser_points", rclcpp::SensorDataQoS(), std::bind(&RaisaController::laser_cb, this, std::placeholders::_1));
    this->nav_status_sub = this->create_subscription<std_msgs::msg::String>("reeman/nav_status", 10, std::bind(&RaisaController::nav_status_cb, this, std::placeholders::_1));
    this->goal_status_sub = this->create_subscription<std_msgs::msg::String>("reeman/goal_status", 10, std::bind(&RaisaController::goal_status_cb, this, std::placeholders::_1));
    this->faces_sub = this->create_subscription<std_msgs::msg::String>("vision/faces", 10, std::bind(&RaisaController::faces_cb, this, std::placeholders::_1));
    this->vf_pose_sub = this->create_subscription<geometry_msgs::msg::PoseStamped>("vision_face/pose", 10, std::bind(&RaisaController::vf_pose_cb, this, std::placeholders::_1));
    this->vf_error_sub = this->create_subscription<geometry_msgs::msg::Vector3Stamped>("vision_face/error", 10, std::bind(&RaisaController::vf_error_cb, this, std::placeholders::_1));
    this->vf_detected_sub = this->create_subscription<std_msgs::msg::Bool>("vision_face/detected", 10, std::bind(&RaisaController::vf_detected_cb, this, std::placeholders::_1));
    this->vf_state_sub = this->create_subscription<std_msgs::msg::String>("vision_face/state", 10, std::bind(&RaisaController::vf_state_cb, this, std::placeholders::_1));
    this->gesture_sub = this->create_subscription<std_msgs::msg::String>("vision/gesture", 10, std::bind(&RaisaController::gesture_cb, this, std::placeholders::_1));
    this->command_sub = this->create_subscription<std_msgs::msg::String>("mission/command", 10, std::bind(&RaisaController::command_cb, this, std::placeholders::_1));
    this->button_sub = this->create_subscription<std_msgs::msg::String>("mission/button", 10, std::bind(&RaisaController::button_cb, this, std::placeholders::_1));
    this->trigger_sub = this->create_subscription<std_msgs::msg::String>("vision_face/trigger", 10, std::bind(&RaisaController::trigger_cb, this, std::placeholders::_1));
    this->start_sub = this->create_subscription<std_msgs::msg::Empty>("mission/start", 10, std::bind(&RaisaController::start_cb, this, std::placeholders::_1));
    this->stop_sub = this->create_subscription<std_msgs::msg::Empty>("mission/stop", 10, std::bind(&RaisaController::stop_cb, this, std::placeholders::_1));
}

// ---- callbacks ----
void RaisaController::pose_cb(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    curr_pose = *msg;
    curr_yaw = getHeading(msg->pose.orientation);
    have_pose = true;
}

void RaisaController::laser_cb(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    std::vector<Vec2> pts;
    sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x"), iy(*msg, "y");
    for (; ix != ix.end(); ++ix, ++iy) pts.push_back({*ix, *iy});
    laser_points = std::move(pts);
}

void RaisaController::nav_status_cb(const std_msgs::msg::String::SharedPtr msg) {
    auto j = nlohmann::json::parse(msg->data, nullptr, false);
    if (j.is_discarded()) return;
    nav_status.res = j.value("res", 6);
    nav_status.reason = j.value("reason", 0);
    nav_status.dist = j.value("dist", 0.0);
}

void RaisaController::goal_status_cb(const std_msgs::msg::String::SharedPtr msg) {
    if (msg->data == "sent") goal_sent = true;
    else if (msg->data.rfind("rejected", 0) == 0) goal_rejected = msg->data;
}

void RaisaController::faces_cb(const std_msgs::msg::String::SharedPtr msg) {
    FaceFrame fr;
    if (!parseFaceFrame(msg->data, fr)) { RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "vision/faces: bad message"); return; }
    faces = fr;
    faces_rx = this->now();
    have_faces = true;
}

void RaisaController::vf_pose_cb(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    vf.x = msg->pose.position.x;
    vf.y = msg->pose.position.y;
    vf.z = msg->pose.position.z;
    vf_zero_pose = (vf.x == 0.0 && vf.y == 0.0 && vf.z == 0.0);   // vision_face publishes all zeros while it has no face
    vf_pose_rx = this->now();
    vf_pose_seen = true;
}

void RaisaController::vf_error_cb(const geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
    vf.dist_err = msg->vector.z;                                  // distance - face_dist
    vf_err_rx = this->now();
    vf_err_seen = true;
}

void RaisaController::vf_detected_cb(const std_msgs::msg::Bool::SharedPtr msg) { vf_detected_flag = msg->data; }

void RaisaController::vf_state_cb(const std_msgs::msg::String::SharedPtr msg) {
    vf.state = msg->data;
    vf_state_rx = this->now();
    vf.have_state = true;
}

void RaisaController::gesture_cb(const std_msgs::msg::String::SharedPtr msg) {
    GestureState gs;
    if (!parseGestureJson(msg->data, gs)) { RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "vision/gesture: bad message"); return; }
    gesture = gs;
    gesture_rx = this->now();
    have_gesture = true;
}

void RaisaController::command_cb(const std_msgs::msg::String::SharedPtr msg) { commands.push_back(msg->data); if (commands.size() > 4) commands.pop_front(); }
void RaisaController::button_cb(const std_msgs::msg::String::SharedPtr msg) { buttons.push_back(msg->data); if (buttons.size() > 8) buttons.pop_front(); }

std::optional<std::string> RaisaController::popCommand() {
    if (commands.empty()) return std::nullopt;
    std::string c = commands.front(); commands.pop_front(); return c;
}
std::optional<std::string> RaisaController::popButton() {
    if (buttons.empty()) return std::nullopt;
    std::string b = buttons.front(); buttons.pop_front(); return b;
}
void RaisaController::clearButtons() { buttons.clear(); }
void RaisaController::trigger_cb(const std_msgs::msg::String::SharedPtr msg) { triggers.push_back(msg->data); if (triggers.size() > 8) triggers.pop_front(); }
std::optional<std::string> RaisaController::popTrigger() {
    if (triggers.empty()) return std::nullopt;
    std::string t = triggers.front(); triggers.pop_front(); return t;
}
void RaisaController::clearTriggers() { triggers.clear(); }
void RaisaController::publishVisionOrder(const std::string &text) { std_msgs::msg::String m; m.data = text; vision_order_pub->publish(m); }
void RaisaController::publishUi(const std::string &json) { std_msgs::msg::String m; m.data = json; ui_pub->publish(m); }

void RaisaController::start_cb(const std_msgs::msg::Empty::SharedPtr) { start_requested = true; }
void RaisaController::stop_cb(const std_msgs::msg::Empty::SharedPtr) { stop_requested = true; }

// ---- get functions ----
geometry_msgs::msg::PoseStamped RaisaController::getCurrentPose() { return curr_pose; }
double RaisaController::getCurrentYaw() { return curr_yaw; }
bool RaisaController::havePose() { return have_pose; }
std::vector<Vec2> RaisaController::getLaserPoints() { return laser_points; }
NavStatus RaisaController::getNavStatus() { return nav_status; }
FaceFrame RaisaController::getFaceFrame() { return faces; }
VisionFaceData RaisaController::getVisionFace() {
    VisionFaceData d = vf;
    const rclcpp::Time t = this->now();
    d.state_age = vf.have_state ? (t - vf_state_rx).seconds() : 1e9;
    d.pose_age = vf_pose_seen ? (t - vf_pose_rx).seconds() : 1e9;
    d.have_err = vf_err_seen;
    d.err_age = vf_err_seen ? (t - vf_err_rx).seconds() : 1e9;
    d.dist_err = vf.dist_err;
    d.detected = vf_pose_seen && vf_detected_flag && !vf_zero_pose;
    return d;
}
GestureState RaisaController::getGestureState() { return gesture; }
double RaisaController::getGestureAge() { return have_gesture ? (this->now() - gesture_rx).seconds() : 1e9; }
double RaisaController::getFaceAge() { return have_faces ? (this->now() - faces_rx).seconds() : 1e9; }

bool RaisaController::isBridgeConnected() {
    return goal_pub->get_subscription_count() > 0 && cancel_pub->get_subscription_count() > 0 && goal_status_sub->get_publisher_count() > 0;
}

void RaisaController::resetGoalAck() { goal_sent = false; goal_rejected.clear(); }
bool RaisaController::isGoalSent() { return goal_sent; }
std::string RaisaController::getGoalRejected() { return goal_rejected; }

bool RaisaController::isStartRequested() { return start_requested; }
void RaisaController::clearStartRequest() { start_requested = false; }
bool RaisaController::isStopRequested() { return stop_requested; }
void RaisaController::clearStopRequest() { stop_requested = false; }

// ---- publish functions ----
void RaisaController::publishGoal(double x, double y, double yaw) {
    geometry_msgs::msg::PoseStamped g;
    g.header.frame_id = "map";
    g.header.stamp = this->now();
    g.pose.position.x = x;
    g.pose.position.y = y;
    setHeading(g.pose.orientation, yaw);
    goal_pub->publish(g);
}

void RaisaController::publishCancel() { cancel_pub->publish(std_msgs::msg::Empty()); }

void RaisaController::publishVelocity(double vx, double vth) {
    geometry_msgs::msg::Twist t;
    t.linear.x = vx;
    t.angular.z = vth;
    vel_pub->publish(t);
}

void RaisaController::publishVisionPause(bool paused) {
    std_msgs::msg::Bool b;
    b.data = paused;
    vf_pause_pub->publish(b);
}

void RaisaController::publishSay(const std::string &text) {
    std_msgs::msg::String m;
    m.data = text;
    say_pub->publish(m);
}

void RaisaController::publishState(const std::string &state) {
    std_msgs::msg::String m;
    m.data = state;
    state_pub->publish(m);
}
