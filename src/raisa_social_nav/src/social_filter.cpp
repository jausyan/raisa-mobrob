// Social speed filter: sits between Nav2 (/cmd_vel_nav_out) and the robot (/cmd_vel).
//  1. detects person-sized clusters in the 2D LaserScan
//  2. slows down smoothly inside a proxemic radius (stop at d_stop, full speed at d_slow)
//  3. nudges the heading away from the person (keep-right bias when head-on)
//  4. publishes RViz markers of detected people + their personal-space circle
#include <algorithm>
#include <cmath>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

struct P { double x, y; };

class SocialFilter : public rclcpp::Node {
public:
  SocialFilter() : Node("social_filter"), tf_buf_(get_clock()), tf_(tf_buf_) {
    d_stop_  = declare_parameter("d_stop", 0.6);
    d_slow_  = declare_parameter("d_slow", 1.8);
    k_rep_   = declare_parameter("k_repulsion", 0.5);
    min_w_   = declare_parameter("leg_min_width", 0.08);
    max_w_   = declare_parameter("leg_max_width", 0.40);
    gap_     = declare_parameter("cluster_gap", 0.12);

    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).transient_local().reliable(),
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr m) { map_ = m; });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::SharedPtr m) { onScan(*m); });
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel_in", 10, [this](geometry_msgs::msg::Twist::SharedPtr m) { onCmd(*m); });
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_out", 10);
    mk_pub_  = create_publisher<visualization_msgs::msg::MarkerArray>("social/people", 10);
  }

private:
  void onScan(const sensor_msgs::msg::LaserScan& s) {
    std::vector<std::vector<P>> clusters;
    std::vector<P> cur;
    for (size_t i = 0; i < s.ranges.size(); ++i) {
      double r = s.ranges[i];
      if (!std::isfinite(r) || r < s.range_min || r > 3.5) continue;
      double a = s.angle_min + i * s.angle_increment;
      P p{r * std::cos(a), r * std::sin(a)};
      if (!cur.empty() && std::hypot(p.x - cur.back().x, p.y - cur.back().y) > gap_) {
        clusters.push_back(cur); cur.clear();
      }
      cur.push_back(p);
    }
    if (!cur.empty()) clusters.push_back(cur);

    people_.clear();
    for (auto& c : clusters) {
      if (c.size() < 3) continue;
      double w = std::hypot(c.front().x - c.back().x, c.front().y - c.back().y);
      if (w < min_w_ || w > max_w_) continue;            // not leg/body sized
      P m{0, 0};
      for (auto& p : c) { m.x += p.x; m.y += p.y; }
      m.x /= c.size(); m.y /= c.size();
      if (onStaticMap(m, s.header)) continue;            // pillar / wall known from the map
      people_.push_back(m);
    }
    publishMarkers(s.header);
  }

  // true if the point (in the scan frame) lies on/next to an occupied cell of the static map
  bool onStaticMap(const P& p, const std_msgs::msg::Header& h) {
    if (!map_) return false;                              // no map yet -> can't tell
    geometry_msgs::msg::PointStamped in, out;
    in.header = h; in.point.x = p.x; in.point.y = p.y;
    try { out = tf_buf_.transform(in, map_->header.frame_id, tf2::durationFromSec(0.1)); }
    catch (const tf2::TransformException&) { return true; }   // no localization -> assume static (safe: no phantom people)
    const auto& i = map_->info;
    int cx = static_cast<int>((out.point.x - i.origin.position.x) / i.resolution);
    int cy = static_cast<int>((out.point.y - i.origin.position.y) / i.resolution);
    int r = static_cast<int>(std::ceil(0.25 / i.resolution));
    for (int dy = -r; dy <= r; ++dy)
      for (int dx = -r; dx <= r; ++dx) {
        int x = cx + dx, y = cy + dy;
        if (x < 0 || y < 0 || x >= static_cast<int>(i.width) || y >= static_cast<int>(i.height)) continue;
        if (map_->data[y * i.width + x] > 50) return true;
      }
    return false;
  }

  void onCmd(geometry_msgs::msg::Twist c) {
    // consider people in front of the robot, inside the corridor it is driving into
    const P* near = nullptr; double dmin = 1e9;
    for (auto& p : people_) {
      if (p.x <= 0.0 || std::fabs(p.y) > 1.0) continue;
      double d = std::hypot(p.x, p.y);
      if (d < dmin) { dmin = d; near = &p; }
    }
    if (near && c.linear.x > 0.0) {
      double scale = std::clamp((dmin - d_stop_) / (d_slow_ - d_stop_), 0.0, 1.0);
      c.linear.x *= scale;
      if (dmin < d_slow_) {
        // person on the left (y>0) -> turn right (negative z); dead ahead -> pass on the right
        double side = std::fabs(near->y) < 0.05 ? 1.0 : (near->y > 0 ? 1.0 : -1.0);
        c.angular.z += -side * k_rep_ * (1.0 - dmin / d_slow_);
      }
    }
    cmd_pub_->publish(c);
  }

  void publishMarkers(const std_msgs::msg::Header& h) {
    visualization_msgs::msg::MarkerArray arr;
    visualization_msgs::msg::Marker del; del.action = visualization_msgs::msg::Marker::DELETEALL;
    arr.markers.push_back(del);
    int id = 0;
    for (auto& p : people_) {
      visualization_msgs::msg::Marker m;
      m.header = h; m.ns = "people"; m.id = id++;
      m.type = visualization_msgs::msg::Marker::CYLINDER;
      m.pose.position.x = p.x; m.pose.position.y = p.y; m.pose.position.z = 0.02;
      m.pose.orientation.w = 1.0;
      m.scale.x = m.scale.y = 2.0 * d_slow_; m.scale.z = 0.02;   // slow-down zone
      m.color.r = 1.0; m.color.g = 0.5; m.color.a = 0.25;
      arr.markers.push_back(m);
      m.id = id++; m.scale.x = m.scale.y = 2.0 * d_stop_; m.color.r = 1.0; m.color.g = 0.0; m.color.a = 0.4;
      arr.markers.push_back(m);
    }
    mk_pub_->publish(arr);
  }

  double d_stop_, d_slow_, k_rep_, min_w_, max_w_, gap_;
  std::vector<P> people_;
  nav_msgs::msg::OccupancyGrid::SharedPtr map_;
  tf2_ros::Buffer tf_buf_;
  tf2_ros::TransformListener tf_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr mk_pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SocialFilter>());
}
