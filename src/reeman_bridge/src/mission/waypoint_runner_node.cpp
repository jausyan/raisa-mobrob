// Runs a list of waypoints NAMED on the Reeman base (created in its web UI), in order, optionally looping.
//   ros2 launch reeman_bridge waypoints.launch.py waypoints:=A,B,C loop:=true
// Uses the bridge: publishes goto_waypoint, watches reeman/nav_status (NavMonitor decides started/arrived/failed).
#include <algorithm>
#include <chrono>
#include <string>
#include <vector>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include "nav_monitor_.hpp"

using namespace std::chrono_literals;

class WaypointRunner : public rclcpp::Node {
public:
  WaypointRunner() : Node("waypoint_runner") {
    names_ = declare_parameter<std::vector<std::string>>("waypoints", std::vector<std::string>{""});
    names_.erase(std::remove(names_.begin(), names_.end(), std::string()), names_.end());
    auto csv = declare_parameter<std::string>("waypoints_csv", "");   // "A,B,C": easier from the command line
    for (size_t i = 0, j; i < csv.size(); i = j + 1) {
      j = csv.find(',', i); if (j == std::string::npos) j = csv.size();
      if (j > i) names_.push_back(csv.substr(i, j - i));
    }
    loop_  = declare_parameter<bool>("loop", false);
    dwell_ = declare_parameter<double>("dwell_s", 3.0);
    NavMonitorParams np;
    np.arrive_dist = declare_parameter<double>("arrive_dist", np.arrive_dist);
    np.goal_timeout = declare_parameter<double>("goal_timeout_s", np.goal_timeout);
    np.start_timeout = declare_parameter<double>("start_timeout_s", 5.0);
    monitor_ = NavMonitor(np);

    pub_ = create_publisher<std_msgs::msg::String>("goto_waypoint", 10);
    subs_.push_back(create_subscription<std_msgs::msg::String>("reeman/nav_status", 10, [this](std_msgs::msg::String::SharedPtr m) {
      auto j = nlohmann::json::parse(m->data, nullptr, false);
      if (!j.is_discarded()) monitor_.onStatus(j.value("res", 6), j.value("reason", 0), j.value("dist", 0.0)); }));
    subs_.push_back(create_subscription<std_msgs::msg::String>("reeman/waypoints", rclcpp::QoS(1).transient_local().reliable(), [this](std_msgs::msg::String::SharedPtr m) {
      known_.clear();
      for (auto& w : nlohmann::json::parse(m->data, nullptr, false)) if (w.contains("name")) known_.push_back(w["name"]);
      have_wp_ = true; }));
    timer_ = create_wall_timer(200ms, [this] { tick(); });
  }

private:
  enum class S { WAIT_WP, SEND, MOVING, DWELL, DONE } s_ = S::WAIT_WP;
  double t() { return now().seconds(); }

  void tick() {
    switch (s_) {
      case S::WAIT_WP:
        if (names_.empty()) { RCLCPP_ERROR_ONCE(get_logger(), "parameter 'waypoints' is empty"); return; }
        if (!have_wp_) { RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000, "waiting for reeman/waypoints ..."); return; }
        for (auto& n : names_)
          if (std::find(known_.begin(), known_.end(), n) == known_.end()) {
            RCLCPP_ERROR(get_logger(), "waypoint '%s' does not exist on the robot (create it in the Reeman web UI)", n.c_str());
            s_ = S::DONE; return; }
        s_ = S::SEND; break;
      case S::SEND: {
        std_msgs::msg::String m; m.data = names_[idx_]; pub_->publish(m);
        RCLCPP_INFO(get_logger(), "-> waypoint %zu/%zu '%s'", idx_ + 1, names_.size(), m.data.c_str());
        monitor_.begin(t()); s_ = S::MOVING; break; }
      case S::MOVING: {
        std::string why;
        switch (monitor_.step(t(), why)) {
          case NavEvent::ARRIVED: RCLCPP_INFO(get_logger(), "arrived at '%s'", names_[idx_].c_str()); t_dwell_ = t(); s_ = S::DWELL; break;
          case NavEvent::FAILED:  RCLCPP_ERROR(get_logger(), "waypoint '%s': %s -> stopping", names_[idx_].c_str(), why.c_str()); s_ = S::DONE; break;
          default: break;
        }
        break; }
      case S::DWELL:
        if (t() - t_dwell_ >= dwell_) {
          if (++idx_ >= names_.size()) {
            if (loop_) idx_ = 0; else { RCLCPP_INFO(get_logger(), "all waypoints done"); s_ = S::DONE; return; }
          }
          s_ = S::SEND;
        }
        break;
      case S::DONE: break;
    }
  }

  std::vector<std::string> names_, known_;
  bool loop_, have_wp_ = false;
  double dwell_, t_dwell_ = 0;
  size_t idx_ = 0;
  NavMonitor monitor_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WaypointRunner>());
}
