// Bridges the Reeman SLAM web API (HTTP/JSON, port 80) to ROS 2. The base exposes no ROS topics itself.
//
//   Reeman -> ROS 2   pose -> reeman/pose + TF map->base_link        laser -> reeman/laser_points (PointCloud2)
//                     map -> reeman/map (OccupancyGrid)              global plan -> reeman/global_plan
//                     nav status -> reeman/nav_status, reeman/nav_state   mode -> reeman/mode
//                     waypoints -> reeman/waypoints, reeman/waypoint_markers
//   ROS 2 -> Reeman   goal_pose -> /cmd/nav (safety gate, see checkGoal)  goto_waypoint -> /cmd/nav_name
//                     cancel -> /cmd/cancel_goal      max_speed -> /cmd/max_speed      cmd_vel -> /cmd/speed (watchdog)
//                     services mapping/start | mapping/save | mapping/nav_mode | cancel_goal
//   reeman/goal_status reports "sent" / "rejected: <why>" / "cancelled" for every command.
#include <algorithm>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include "reeman_.hpp"
#include "base_cmd_.hpp"
#include "map_.hpp"
#include "markers_.hpp"
#include "math_.hpp"

using namespace std::chrono_literals;
using Trigger = std_srvs::srv::Trigger;

class ReemanBridge : public rclcpp::Node {
public:
  ReemanBridge() : Node("reeman_bridge") {
    base_url_   = declare_parameter<std::string>("base_url", "http://127.0.0.1:8080");
    map_frame_  = declare_parameter<std::string>("map_frame", "map");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    laser_frame_= declare_parameter<std::string>("laser_frame", "map");
    pose_scale_ = declare_parameter<double>("pose_scale", 1.0);              // reeman units -> metres (verified: 1.0)
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    max_vx_     = declare_parameter<double>("max_vx", 0.4);                  // safety clamp on the cmd_vel pass-through
    max_vth_    = declare_parameter<double>("max_vth", 0.6);
    lim_.max_turn_deg   = declare_parameter<double>("max_turn_deg", lim_.max_turn_deg);        // base_turn / base_move: the base does the motion itself
    lim_.max_turn_speed = declare_parameter<double>("max_turn_speed", lim_.max_turn_speed);
    lim_.max_move_cm    = declare_parameter<double>("max_move_cm", lim_.max_move_cm);
    lim_.max_move_speed = declare_parameter<double>("max_move_speed", lim_.max_move_speed);
    cmd_timeout_= declare_parameter<double>("cmd_timeout", 0.5);
    nav_speed_  = declare_parameter<double>("nav_max_speed", 0.4);           // set before every goal (API range 0.3..1.0)
    need_estop_ = declare_parameter<bool>("require_estop_released", true);
    check_map_  = declare_parameter<bool>("check_goal_on_map", true);
    clearance_  = declare_parameter<double>("goal_clearance", 0.25);         // m of known free space required around a goal
    map_repub_  = declare_parameter<double>("map_republish_s", 10.0);        // 0 = publish once (latched only)
    mode_map_   = declare_parameter<int>("mode_mapping", 1);
    mode_nav_   = declare_parameter<int>("mode_navigation", 2);
    ReemanPaths paths;
    paths.nav_status = declare_parameter<std::string>("nav_status_path", paths.nav_status);
    paths.mode       = declare_parameter<std::string>("mode_path", paths.mode);
    paths.waypoints  = declare_parameter<std::string>("waypoints_path", paths.waypoints);
    api_ = std::make_unique<ReemanApi>(base_url_, paths);

    auto latched = rclcpp::QoS(1).transient_local().reliable();
    pose_pub_  = create_publisher<geometry_msgs::msg::PoseStamped>("reeman/pose", 10);
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("reeman/laser_points", rclcpp::SensorDataQoS());
    plan_pub_  = create_publisher<nav_msgs::msg::Path>("reeman/global_plan", 1);
    state_pub_ = create_publisher<std_msgs::msg::Int32>("reeman/nav_state", 10);
    raw_pub_   = create_publisher<std_msgs::msg::String>("reeman/nav_status", 10);
    map_pub_   = create_publisher<nav_msgs::msg::OccupancyGrid>("reeman/map", latched);
    mode_pub_  = create_publisher<std_msgs::msg::Int32>("reeman/mode", 10);
    gstat_pub_ = create_publisher<std_msgs::msg::String>("reeman/goal_status", 10);
    wp_pub_    = create_publisher<std_msgs::msg::String>("reeman/waypoints", latched);
    wpm_pub_   = create_publisher<MarkerArray>("reeman/waypoint_markers", latched);
    tf_pub_    = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    subs_.push_back(create_subscription<geometry_msgs::msg::PoseStamped>("goal_pose", 10,
      [this](geometry_msgs::msg::PoseStamped::SharedPtr m) { onGoal(*m); }));
    subs_.push_back(create_subscription<std_msgs::msg::Float32>("max_speed", 10,
      [this](std_msgs::msg::Float32::SharedPtr m) { if (!api_->setMaxSpeed(m->data)) warnThrottled("/cmd/max_speed"); }));
    subs_.push_back(create_subscription<geometry_msgs::msg::Twist>("cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::SharedPtr m) { last_cmd_ = *m; last_cmd_time_ = now(); }));
    subs_.push_back(create_subscription<geometry_msgs::msg::Vector3Stamped>("base_turn", 10,
      [this](geometry_msgs::msg::Vector3Stamped::SharedPtr m) { onBaseTurn(m->vector.x, m->vector.y); }));
    subs_.push_back(create_subscription<geometry_msgs::msg::Vector3Stamped>("base_move", 10,
      [this](geometry_msgs::msg::Vector3Stamped::SharedPtr m) { onBaseMove(m->vector.x, m->vector.y); }));
    subs_.push_back(create_subscription<std_msgs::msg::Empty>("cancel", 10,
      [this](std_msgs::msg::Empty::SharedPtr) {
        bool ok = api_->cancelGoal();
        RCLCPP_WARN(get_logger(), "cancel requested (%s)", ok ? "ok" : "base unreachable");
        gstat("cancelled"); }));
    subs_.push_back(create_subscription<std_msgs::msg::String>("goto_waypoint", 10,
      [this](std_msgs::msg::String::SharedPtr m) {
        if (api_->postNavName(m->data)) RCLCPP_INFO(get_logger(), "nav_name '%s' sent", m->data.c_str());
        else RCLCPP_ERROR(get_logger(), "nav_name '%s' FAILED", m->data.c_str()); }));

    srvs_.push_back(trigger("mapping/start", [this] { return reply(api_->setMode(mode_map_), "mapping mode requested; drive the robot, then call mapping/save"); }));
    srvs_.push_back(trigger("mapping/save", [this] {
      bool ok = api_->saveMap();
      if (ok) api_->setMode(mode_nav_);                                      // same sequence io_reeman uses
      return reply(ok, "map saved, switching to navigation mode"); }));
    srvs_.push_back(trigger("mapping/nav_mode", [this] { return reply(api_->setMode(mode_nav_), "navigation mode requested"); }));
    srvs_.push_back(trigger("cancel_goal", [this] { return reply(api_->cancelGoal(), "cancelled"); }));

    poll_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    cmd_group_  = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    timers_.push_back(create_wall_timer(100ms, [this] { pollPose(); }, poll_group_));
    timers_.push_back(create_wall_timer(200ms, [this] { pollLaser(); }, poll_group_));
    timers_.push_back(create_wall_timer(300ms, [this] { pollNav(); }, poll_group_));
    timers_.push_back(create_wall_timer(1000ms, [this] { pollSlow(); }, poll_group_));
    timers_.push_back(create_wall_timer(50ms, [this] { driveTick(); }, cmd_group_));       // 50 ms: the servo sends timed pulses
    last_cmd_time_ = now() - rclcpp::Duration::from_seconds(100);
    RCLCPP_INFO(get_logger(), "Reeman bridge -> %s", base_url_.c_str());
  }

private:
  using TriggerReq = std::shared_ptr<Trigger::Request>;
  using TriggerRes = std::shared_ptr<Trigger::Response>;

  // Trigger service whose body returns {success, message}
  rclcpp::Service<Trigger>::SharedPtr trigger(const std::string& name, std::function<std::pair<bool, std::string>()> body) {
    return create_service<Trigger>(name, [body](const TriggerReq, TriggerRes res) { auto r = body(); res->success = r.first; res->message = r.second; });
  }
  static std::pair<bool, std::string> reply(bool ok, const std::string& done) { return {ok, ok ? done : "reeman unreachable"}; }

  void warnThrottled(const char* what) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Reeman API unreachable / bad reply: %s", what);
  }
  void gstat(const std::string& t) { std_msgs::msg::String m; m.data = t; gstat_pub_->publish(m); }

  // ---------------- Reeman -> ROS ----------------
  void pollPose() {
    auto r = api_->getPose();
    if (!r) return warnThrottled("/reeman/pose");
    geometry_msgs::msg::PoseStamped p;
    p.header.stamp = now(); p.header.frame_id = map_frame_;
    p.pose.position.x = r->x * pose_scale_; p.pose.position.y = r->y * pose_scale_;
    setHeading(p.pose.orientation, r->theta);
    pose_pub_->publish(p);
    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped t;
      t.header = p.header; t.child_frame_id = base_frame_;
      t.transform.translation.x = p.pose.position.x; t.transform.translation.y = p.pose.position.y;
      t.transform.rotation = p.pose.orientation;
      tf_pub_->sendTransform(t);
    }
  }

  void pollLaser() {
    auto pts = api_->getLaser();
    if (!pts) return warnThrottled("/reeman/laser");
    sensor_msgs::msg::PointCloud2 c;
    c.header.stamp = now(); c.header.frame_id = laser_frame_;
    sensor_msgs::PointCloud2Modifier mod(c);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(pts->size());
    sensor_msgs::PointCloud2Iterator<float> ix(c, "x"), iy(c, "y"), iz(c, "z");
    for (const auto& p : *pts) { *ix = p.x * pose_scale_; *iy = p.y * pose_scale_; *iz = 0.f; ++ix; ++iy; ++iz; }
    cloud_pub_->publish(c);
  }

  void pollNav() {
    auto s = api_->getNavStatus();
    if (!s) return warnThrottled("nav_status");
    std_msgs::msg::Int32 st; st.data = s->res;
    state_pub_->publish(st);
    std_msgs::msg::String raw; raw.data = s->raw.dump();
    raw_pub_->publish(raw);
  }

  void pollSlow() {
    if (auto m = api_->getMode()) { last_mode_ = *m; std_msgs::msg::Int32 s; s.data = *m; mode_pub_->publish(s); }
    if (auto plan = api_->getGlobalPlan()) {
      nav_msgs::msg::Path path; path.header.stamp = now(); path.header.frame_id = map_frame_;
      for (const auto& p : *plan) {
        geometry_msgs::msg::PoseStamped ps; ps.header = path.header;
        ps.pose.position.x = p.x; ps.pose.position.y = p.y; ps.pose.orientation.w = 1.0;
        path.poses.push_back(ps);
      }
      plan_pub_->publish(path);
    }
    int t = tick_++;
    if (t % 5 == 0) pollWaypoints();
    if (t % (last_mode_ == mode_map_ ? 3 : 5) == 0) pollMap();         // while mapping the map grows: refresh faster
  }

  void pollWaypoints() {
    auto wps = api_->getWaypoints();
    if (!wps) return;
    std_msgs::msg::String raw; raw.data = waypointsToJson(*wps).dump();
    wp_pub_->publish(raw);
    wpm_pub_->publish(waypointMarkers(*wps, pose_scale_, map_frame_, now()));
  }

  void pollMap() {
    auto name = api_->getCurrentMapName();
    if (!name) return;
    bool live = last_mode_ == mode_map_;
    if (!live && *name == map_name_ && map_sent_) {                     // unchanged: re-send for late joiners (RViz over zenoh)
      if (map_repub_ > 0 && (now() - last_map_pub_).seconds() >= map_repub_) { last_grid_.header.stamp = now(); map_pub_->publish(last_grid_); last_map_pub_ = now(); }
      return;
    }
    auto m = api_->getMap();
    if (!m) return warnThrottled("/reeman/map");
    auto g = gridFromReemanMap(*m, pose_scale_, map_frame_);
    g.header.stamp = now();
    map_pub_->publish(g);
    last_grid_ = g;
    { std::lock_guard<std::mutex> l(grid_mx_); grid_ = std::make_shared<const nav_msgs::msg::OccupancyGrid>(g); }
    last_map_pub_ = now(); map_name_ = *name; map_sent_ = true;
    RCLCPP_INFO(get_logger(), "map '%s' published (%dx%d @ %.3f m)", name->c_str(), m->width, m->height, m->resolution);
  }

  // ---------------- ROS -> Reeman ----------------
  // Safety gate: "" if the goal may be sent, else the reason it is refused.
  std::string checkGoal(const geometry_msgs::msg::PoseStamped& g) {
    if (!g.header.frame_id.empty() && g.header.frame_id != map_frame_) return "goal frame must be '" + map_frame_ + "'";
    if (need_estop_) {
      auto b = api_->getBaseState();
      if (!b) return "cannot read base state (base unreachable)";
      if (b->estop_pressed) return "emergency stop is pressed";
    }
    auto mode = api_->getMode();
    if (!mode) return "cannot read base mode";
    if (*mode != mode_nav_) return "base is not in navigation mode";
    if (check_map_) {
      std::shared_ptr<const nav_msgs::msg::OccupancyGrid> gr;
      { std::lock_guard<std::mutex> l(grid_mx_); gr = grid_; }
      if (!gr) return "no map loaded yet";
      return checkGoalOnMap(*gr, g.pose.position.x, g.pose.position.y, clearance_);
    }
    return "";
  }

  void onGoal(const geometry_msgs::msg::PoseStamped& g) {
    std::string why = checkGoal(g);
    if (!why.empty()) { RCLCPP_ERROR(get_logger(), "goal REJECTED: %s", why.c_str()); gstat("rejected: " + why); return; }
    api_->setMaxSpeed(nav_speed_);
    double x = g.pose.position.x / pose_scale_, y = g.pose.position.y / pose_scale_, th = getHeading(g.pose.orientation);
    if (api_->postNav(x, y, th)) { RCLCPP_INFO(get_logger(), "nav goal sent: x=%.2f y=%.2f theta=%.2f", x, y, th); gstat("sent"); }
    else { RCLCPP_ERROR(get_logger(), "nav goal FAILED"); gstat("rejected: /cmd/nav request failed"); }
  }

  // base_turn / base_move: one command, the base executes it (ramp and stop included). x = 0 = stop. Refused while the e-stop is pressed.
  bool baseMotionAllowed() {
    if (!need_estop_) return true;
    auto b = api_->getBaseState();
    if (!b) { warnThrottled("/reeman/base_encode"); return false; }
    if (b->estop_pressed) { RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "base_turn/base_move refused: emergency stop is pressed"); return false; }
    return true;
  }
  void onBaseTurn(double deg, double speed) {
    const BaseTurn t = clampTurn(deg, speed, lim_);
    if (t.stop) { api_->turn(1, 0.0, 0.0); return; }
    if (!baseMotionAllowed()) return;
    if (api_->turn(t.direction, t.angle_deg, t.speed)) RCLCPP_INFO(get_logger(), "base_turn %s %.1f deg @ %.2f accepted", t.direction ? "left" : "right", t.angle_deg, t.speed);
    else warnThrottled("/cmd/turn");
  }
  void onBaseMove(double cm, double speed) {
    const BaseMove m = clampMove(cm, speed, lim_);
    if (m.stop) { api_->move(1, 0.0, 0.0); return; }
    if (!baseMotionAllowed()) return;
    if (api_->move(m.direction, m.distance_cm, m.speed)) RCLCPP_INFO(get_logger(), "base_move %s %.1f cm @ %.2f accepted", m.direction ? "forward" : "back", m.distance_cm, m.speed);
    else warnThrottled("/cmd/move");
  }

  // cmd_vel pass-through with watchdog: the API wants a command every ~300 ms
  void driveTick() {
    if ((now() - last_cmd_time_).seconds() < cmd_timeout_) {
      const double vx = std::clamp(last_cmd_.linear.x, -max_vx_, max_vx_), vth = std::clamp(last_cmd_.angular.z, -max_vth_, max_vth_);
      const bool ok = api_->drive(vx, vth);
      if (!ok) warnThrottled("/cmd/speed");                              // the base refused or is unreachable: say so, do not fail silently
      else if (!driving_) RCLCPP_INFO(get_logger(), "cmd_vel -> /cmd/speed started (vx=%.2f vth=%.2f), base accepted", vx, vth);
      driving_ = true;
    } else if (driving_) {
      api_->drive(0.0, 0.0);                                             // stop once when commands cease
      RCLCPP_INFO(get_logger(), "cmd_vel stopped (no command for %.1f s), zero speed sent", cmd_timeout_);
      driving_ = false;
    }
  }

  std::string base_url_, map_frame_, base_frame_, laser_frame_, map_name_;
  double pose_scale_, max_vx_, max_vth_, cmd_timeout_, nav_speed_, clearance_, map_repub_;
  bool publish_tf_, need_estop_, check_map_, driving_ = false, map_sent_ = false;
  int mode_map_, mode_nav_, last_mode_ = 0, tick_ = 0;
  BaseCmdLimits lim_;
  std::unique_ptr<ReemanApi> api_;
  geometry_msgs::msg::Twist last_cmd_;
  rclcpp::Time last_cmd_time_, last_map_pub_{0, 0, RCL_ROS_TIME};
  nav_msgs::msg::OccupancyGrid last_grid_;
  std::mutex grid_mx_;
  std::shared_ptr<const nav_msgs::msg::OccupancyGrid> grid_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr plan_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr state_pub_, mode_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr raw_pub_, gstat_pub_, wp_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<MarkerArray>::SharedPtr wpm_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_pub_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;      // must stay alive or the subscriptions vanish
  std::vector<rclcpp::ServiceBase::SharedPtr> srvs_;
  std::vector<rclcpp::TimerBase::SharedPtr> timers_;
  rclcpp::CallbackGroup::SharedPtr poll_group_, cmd_group_;
};

int main(int argc, char** argv) {
  Http::globalInit();
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ReemanBridge>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  Http::globalCleanup();
}
