// Waypoints from RViz.
//   "Publish Point" tool (/clicked_point) : adds a waypoint to the queue (numbered markers)
//   "2D Goal Pose"   tool (/rviz_goal)    : adds the LAST waypoint (with the arrow's heading) and STARTS the run.
//                                           With an empty queue it is simply a single goal.
//   /wp/cancel (std_msgs/Empty)           : stop, clear the queue, cancel the Reeman goal.
// Goals go one by one to the bridge (/goal_pose -> /cmd/nav). The bridge applies the safety gate and answers on
// /reeman/goal_status; arrival is decided by NavMonitor from /reeman/nav_status.
#include <chrono>
#include <string>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include "markers_.hpp"
#include "math_.hpp"
#include "nav_monitor_.hpp"
#include "waypoint_queue_.hpp"

using namespace std::chrono_literals;

class RvizWaypoints : public rclcpp::Node {
public:
  RvizWaypoints() : Node("rviz_waypoints") {
    frame_ = declare_parameter<std::string>("frame", "map");
    dwell_ = declare_parameter("dwell_s", 2.0);
    loop_  = declare_parameter("loop", false);
    NavMonitorParams np;
    np.arrive_dist = declare_parameter("arrive_dist", np.arrive_dist);
    np.goal_timeout = declare_parameter("goal_timeout_s", np.goal_timeout);
    np.start_timeout = declare_parameter("start_timeout_s", np.start_timeout);
    monitor_ = NavMonitor(np);

    goal_pub_   = create_publisher<geometry_msgs::msg::PoseStamped>("goal_pose", 10);
    cancel_pub_ = create_publisher<std_msgs::msg::Empty>("cancel", 10);
    mk_pub_     = create_publisher<MarkerArray>("wp/queue_markers", 10);
    state_pub_  = create_publisher<std_msgs::msg::String>("wp/state", 10);

    subs_.push_back(create_subscription<geometry_msgs::msg::PointStamped>("clicked_point", 10,
      [this](geometry_msgs::msg::PointStamped::SharedPtr m) { onPoint(*m); }));
    subs_.push_back(create_subscription<geometry_msgs::msg::PoseStamped>("rviz_goal", 10,
      [this](geometry_msgs::msg::PoseStamped::SharedPtr m) { onGoalTool(*m); }));
    subs_.push_back(create_subscription<std_msgs::msg::Empty>("wp/cancel", 10,
      [this](std_msgs::msg::Empty::SharedPtr) { cancel("cancelled by user"); }));
    subs_.push_back(create_subscription<std_msgs::msg::String>("reeman/nav_status", 10,
      [this](std_msgs::msg::String::SharedPtr m) { onNav(m->data); }));
    subs_.push_back(create_subscription<std_msgs::msg::String>("reeman/goal_status", 10,
      [this](std_msgs::msg::String::SharedPtr m) { onGoalStatus(m->data); }));
    timers_.push_back(create_wall_timer(200ms, [this] { tick(); }));
    timers_.push_back(create_wall_timer(500ms, [this] { publishState(); mk_pub_->publish(queueMarkers(q_, idx_, s_ != S::IDLE, frame_, now())); }));
  }

private:
  enum class S { IDLE, SEND, WAIT_START, MOVING, DWELL } s_ = S::IDLE;
  double t() { return now().seconds(); }

  void onPoint(const geometry_msgs::msg::PointStamped& p) {
    if (s_ != S::IDLE) { RCLCPP_WARN(get_logger(), "run in progress: ignoring clicked point (publish /wp/cancel first)"); return; }
    q_.addPoint(p.point.x, p.point.y);
    RCLCPP_INFO(get_logger(), "waypoint %zu added (%.2f, %.2f). Use '2D Goal Pose' as the last point to start.", q_.size(), p.point.x, p.point.y);
  }

  void onGoalTool(const geometry_msgs::msg::PoseStamped& g) {
    if (s_ != S::IDLE) { RCLCPP_WARN(get_logger(), "run in progress: ignoring goal (publish /wp/cancel first)"); return; }
    q_.addGoal(g.pose.position.x, g.pose.position.y, getHeading(g.pose.orientation));
    idx_ = 0; abort_reason_.clear();
    RCLCPP_INFO(get_logger(), "starting run with %zu waypoint(s)", q_.size());
    s_ = S::SEND;
  }

  void onNav(const std::string& raw) {
    auto j = nlohmann::json::parse(raw, nullptr, false);
    if (j.is_discarded()) return;
    monitor_.onStatus(j.value("res", 6), j.value("reason", 0), j.value("dist", 0.0));
  }

  void onGoalStatus(const std::string& st) {
    if (s_ != S::WAIT_START) return;
    if (st == "sent") sent_ = true;
    else if (st.rfind("rejected", 0) == 0) stop("goal " + st);
  }

  void cancel(const std::string& why) {
    cancel_pub_->publish(std_msgs::msg::Empty());
    q_.clear(); monitor_.reset(); s_ = S::IDLE; abort_reason_ = why;
    RCLCPP_WARN(get_logger(), "%s: queue cleared, Reeman goal cancelled", why.c_str());
  }

  void stop(const std::string& why) {
    RCLCPP_ERROR(get_logger(), "waypoint %zu/%zu: %s -> run stopped", idx_ + 1, q_.size(), why.c_str());
    abort_reason_ = why; q_.clear(); monitor_.reset(); s_ = S::IDLE;
  }

  void tick() {
    switch (s_) {
      case S::IDLE: break;
      case S::SEND: {
        const Waypoint2D& w = q_.at(idx_);
        geometry_msgs::msg::PoseStamped g; g.header.frame_id = frame_; g.header.stamp = now();
        g.pose.position.x = w.x; g.pose.position.y = w.y; setHeading(g.pose.orientation, w.yaw);
        goal_pub_->publish(g);
        sent_ = false; begun_ = false; t_send_ = t(); s_ = S::WAIT_START;
        RCLCPP_INFO(get_logger(), "-> waypoint %zu/%zu (%.2f, %.2f)", idx_ + 1, q_.size(), w.x, w.y);
        break; }
      case S::WAIT_START: case S::MOVING: {
        if (!sent_) {                                                 // the bridge must acknowledge ("sent") before we watch the status
          if (t() - t_send_ > 8.0) stop("no 'sent' acknowledgement from the bridge");
          break;
        }
        if (!begun_) { monitor_.begin(t()); begun_ = true; }
        std::string why;
        switch (monitor_.step(t(), why)) {
          case NavEvent::STARTED: s_ = S::MOVING; break;
          case NavEvent::ARRIVED: RCLCPP_INFO(get_logger(), "arrived at waypoint %zu/%zu", idx_ + 1, q_.size()); t_dwell_ = t(); s_ = S::DWELL; break;
          case NavEvent::FAILED:  cancel_pub_->publish(std_msgs::msg::Empty()); stop(why); break;
          case NavEvent::NONE: break;
        }
        break; }
      case S::DWELL:
        if (t() - t_dwell_ >= dwell_) {
          if (++idx_ >= q_.size()) {
            if (loop_) idx_ = 0;
            else { RCLCPP_INFO(get_logger(), "all %zu waypoints done", q_.size()); q_.clear(); s_ = S::IDLE; break; }
          }
          s_ = S::SEND;
        }
        break;
    }
  }

  void publishState() {
    std_msgs::msg::String m;
    const std::string n = std::to_string(idx_ + 1) + "/" + std::to_string(q_.size());
    switch (s_) {
      case S::IDLE: m.data = q_.empty() ? ("IDLE" + (abort_reason_.empty() ? "" : " (last: " + abort_reason_ + ")")) : "COLLECTING " + std::to_string(q_.size()) + " point(s)"; break;
      case S::SEND: case S::WAIT_START: m.data = "STARTING " + n; break;
      case S::MOVING: m.data = "MOVING " + n + " dist=" + std::to_string(monitor_.distance()).substr(0, 4) + "m"; break;
      case S::DWELL: m.data = "AT WAYPOINT " + n; break;
    }
    state_pub_->publish(m);
  }

  std::string frame_, abort_reason_;
  double dwell_, t_dwell_ = 0, t_send_ = 0;
  bool loop_, sent_ = false, begun_ = false;
  size_t idx_ = 0;
  WaypointQueue q_;
  NavMonitor monitor_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr cancel_pub_;
  rclcpp::Publisher<MarkerArray>::SharedPtr mk_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;      // must stay alive or the subscriptions vanish
  std::vector<rclcpp::TimerBase::SharedPtr> timers_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RvizWaypoints>());
}
