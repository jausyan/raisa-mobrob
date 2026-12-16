// Quick test of moveTo(): go to mission.wp_x[0], mission.wp_y[0], mission.wp_yaw[0] and stop. Does not wait for
// /mission/start, so only run it when somebody is at the e-stop.
//   ros2 run raisa_control testing --ros-args --params-file <config.yaml>
#include "control_.hpp"
#include "math_.hpp"
#include "nav_monitor_.hpp"
#include "raisa_controller_.hpp"
#include <vector>
#define RATE 10.0

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::Rate rate(RATE);
    auto node = std::make_shared<RaisaController>();

    std::vector<double> wp_x, wp_y, wp_yaw;
    NavMonitorParams nav;
    node->declare_parameter<std::vector<double>>("mission.wp_x", std::vector<double>{0.0});
    node->declare_parameter<std::vector<double>>("mission.wp_y", std::vector<double>{0.0});
    node->declare_parameter<std::vector<double>>("mission.wp_yaw", std::vector<double>{0.0});
    node->declare_parameter<double>("nav.arrive_dist", 0.6);
    node->declare_parameter<double>("nav.start_timeout_s", 8.0);
    node->declare_parameter<double>("nav.goal_timeout_s", 300.0);
    node->get_parameter("mission.wp_x", wp_x);
    node->get_parameter("mission.wp_y", wp_y);
    node->get_parameter("mission.wp_yaw", wp_yaw);
    node->get_parameter("nav.arrive_dist", nav.arrive_dist);
    node->get_parameter("nav.start_timeout_s", nav.start_timeout);
    node->get_parameter("nav.goal_timeout_s", nav.goal_timeout);

    if (wp_x.empty() || wp_x.size() != wp_y.size() || wp_x.size() != wp_yaw.size()) {
        RCLCPP_ERROR(node->get_logger(), "mission.wp_x / wp_y / wp_yaw must have the same, non-zero length -> ABORT");
        rclcpp::shutdown();
        return 1;
    }

    bool ok = moveTo(node, rate, wp_x[0], wp_y[0], wp_yaw[0], nav);   // deliberately no waitForPose: moveTo has to cope with it
    stopRobot(node);
    RCLCPP_INFO(node->get_logger(), "=== %s ===", ok ? "ARRIVED" : "FAILED");
    rclcpp::shutdown();
    return ok ? 0 : 1;
}
