// Social supervisor (phase 2): the Reeman base keeps planning / avoiding; this node supervises it.
//   * finds MOVING person-sized blobs in reeman/laser_points (static pillars / walls never move -> ignored)
//   * SLOW: person ahead within d_slow -> lower Reeman's max_speed (API floor 0.3 m/s)
//   * HOLD: person within d_stop       -> cancel the goal (robot stops) and remember it
//   * RESUME: clear for resume_delay   -> re-send the remembered goal
// Logic lives in social_.hpp (detectBlobs / PeopleTracker / SocialPolicy); this file only wires ROS.
#include <chrono>
#include <cmath>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include "markers_.hpp"
#include "math_.hpp"
#include "social_.hpp"

using namespace std::chrono_literals;

class SocialSupervisor : public rclcpp::Node {
public:
  SocialSupervisor() : Node("social_supervisor") {
    SocialParams sp;
    sp.d_stop = declare_parameter("d_stop", sp.d_stop);
    sp.d_slow = declare_parameter("d_slow", sp.d_slow);
    sp.d_resume = declare_parameter("d_resume", sp.d_resume);
    sp.resume_delay = declare_parameter("resume_delay", sp.resume_delay);
    sp.v_max = declare_parameter("v_max", sp.v_max);
    sp.v_min = declare_parameter("v_min", sp.v_min);
    PersonParams pp;
    pp.min_size = declare_parameter("person_min_size", pp.min_size);
    pp.max_size = declare_parameter("person_max_size", pp.max_size);
    pp.cluster_radius = declare_parameter("cluster_radius", pp.cluster_radius);
    pp.move_threshold = declare_parameter("move_threshold", pp.move_threshold);
    pp.sticky_s = declare_parameter("moving_sticky_s", pp.sticky_s);
    pp.range = declare_parameter("detect_range", pp.range);
    fov_ = declare_parameter("fov_deg", 70.0) * DEG2RAD;
    sp_ = sp; pp_ = pp; policy_ = SocialPolicy(sp); tracker_ = PeopleTracker(pp);

    subs_.push_back(create_subscription<sensor_msgs::msg::PointCloud2>("reeman/laser_points", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::SharedPtr m) { onCloud(*m); }));
    subs_.push_back(create_subscription<geometry_msgs::msg::PoseStamped>("reeman/pose", 10,
      [this](geometry_msgs::msg::PoseStamped::SharedPtr m) { robot_ = {m->pose.position.x, m->pose.position.y}; yaw_ = getHeading(m->pose.orientation); have_pose_ = true; }));
    subs_.push_back(create_subscription<geometry_msgs::msg::PoseStamped>("goal_pose", 10,
      [this](geometry_msgs::msg::PoseStamped::SharedPtr m) { goal_ = *m; have_goal_ = true; }));
    subs_.push_back(create_subscription<std_msgs::msg::Int32>("reeman/nav_state", 10, [this](std_msgs::msg::Int32::SharedPtr m) {
      bool changed = m->data != nav_state_;
      nav_state_ = m->data;   // react to a *change* into done/cancelled only (a stale value must not drop a fresh goal)
      if (changed && (nav_state_ == 3 || nav_state_ == 4) && policy_.state() != SocialState::HOLD) have_goal_ = false; }));

    speed_pub_  = create_publisher<std_msgs::msg::Float32>("max_speed", 10);
    goal_pub_   = create_publisher<geometry_msgs::msg::PoseStamped>("goal_pose", 10);
    cancel_pub_ = create_publisher<std_msgs::msg::Empty>("cancel", 10);
    state_pub_  = create_publisher<std_msgs::msg::String>("social/state", 10);
    marker_pub_ = create_publisher<MarkerArray>("social/people", 10);
    timer_ = create_wall_timer(100ms, [this] { tick(); });
  }

private:
  double t() { return now().seconds(); }

  void onCloud(const sensor_msgs::msg::PointCloud2& c) {
    if (!have_pose_) return;
    std::vector<Vec2> pts;
    sensor_msgs::PointCloud2ConstIterator<float> ix(c, "x"), iy(c, "y");
    for (; ix != ix.end(); ++ix, ++iy) pts.push_back({*ix, *iy});
    tracker_.update(detectBlobs(pts, robot_, pp_), t());
  }

  void tick() {
    double dmin = 1e9;
    auto people = tracker_.people(t());
    for (const auto& p : people) {
      double d = dist(p.pos, robot_);
      double bearing = wrapAngle(std::atan2(p.pos.y - robot_.y, p.pos.x - robot_.x) - yaw_);
      if (std::fabs(bearing) < fov_ || d < sp_.d_stop) dmin = std::min(dmin, d);   // ahead of us, or already too close
    }
    bool navigating = nav_state_ == 1 || nav_state_ == 6;
    SocialAction a = policy_.step(dmin, navigating, have_goal_, t());

    if (a.cancel_goal) {
      hold_goal_ = goal_;
      cancel_pub_->publish(std_msgs::msg::Empty());
      RCLCPP_WARN(get_logger(), "person %.2f m ahead -> HOLD (goal cancelled)", dmin);
    }
    if (a.resume_goal) {
      RCLCPP_INFO(get_logger(), "path clear -> RESUME");
      auto g = hold_goal_; g.header.stamp = now();
      goal_pub_->publish(g);                                     // the bridge re-sends it to Reeman
    }
    if (a.state != SocialState::HOLD) setSpeed(a.max_speed);

    std_msgs::msg::String s;
    s.data = std::string(a.state == SocialState::CLEAR ? "CLEAR" : a.state == SocialState::SLOW ? "SLOW" : "HOLD") +
             (dmin < 1e8 ? " nearest=" + std::to_string(dmin).substr(0, 4) + "m" : "");
    state_pub_->publish(s);
    marker_pub_->publish(peopleMarkers(people, sp_.d_slow, sp_.d_stop, "map", now()));
  }

  void setSpeed(double v) {
    double tt = t();
    if (std::fabs(v - last_speed_) < 0.05 && tt - last_speed_t_ < 2.0) return;
    std_msgs::msg::Float32 m; m.data = static_cast<float>(v); speed_pub_->publish(m);
    last_speed_ = v; last_speed_t_ = tt;
  }

  SocialParams sp_; PersonParams pp_; SocialPolicy policy_; PeopleTracker tracker_;
  double fov_, yaw_ = 0, last_speed_ = -1, last_speed_t_ = 0;
  Vec2 robot_;
  bool have_pose_ = false, have_goal_ = false;
  geometry_msgs::msg::PoseStamped goal_, hold_goal_;
  int nav_state_ = 0;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr speed_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr cancel_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SocialSupervisor>());
}
