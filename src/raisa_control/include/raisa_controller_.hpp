#ifndef RAISA_CONTROLLER_HPP
#define RAISA_CONTROLLER_HPP

/**
 * Every mission and test program needs the same interface to the robot, so it lives in this one node class
 * (do not repeat yourself) and can be extended for other missions.
 *
 * The node is the interface to reeman_bridge (which talks HTTP to the Reeman base) and to the vision side:
 * it owns the publishers, subscribers and the latest data, so the control functions in control_.hpp only need
 * a shared pointer to this node plus the parameters that matter (e.g. moveTo(node, rate, x, y, z, ...)).
 *
 * Topics (all relative, the launch file / zenoh decide the namespace):
 *   in : reeman/pose, reeman/laser_points, reeman/nav_status, reeman/goal_status   (reeman_bridge)
 *        vision/faces (std_msgs/String JSON, see vision_.hpp)                       (raisa-vision, source "faces")
 *        vision_face/pose, vision_face/detected, vision_face/state                  (vision_face package, source "vision_face")
 *        mission/start, mission/stop                                               (operator)
 *   out: goal_pose, cancel, cmd_vel, vision_face/pause                                              (reeman_bridge)
 *        mission/state, mission/say
 */

#include <deque>
#include <optional>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include "math_.hpp"
#include "vision_.hpp"
#include "gesture_.hpp"

struct NavStatus {
    int res{6};            // Reeman nav_status res: 6 idle/accepted, 1 moving, 3 finished, 4 stopped
    int reason{0};
    double dist{0.0};      // distance to the goal (m)
};

class RaisaController : public rclcpp::Node {
public:
    RaisaController();

    // Get functions to retrieve the current state (data is refreshed by rclcpp::spin_some(node))
    geometry_msgs::msg::PoseStamped getCurrentPose();      // map frame
    double getCurrentYaw();                                // rad
    bool havePose();
    std::vector<Vec2> getLaserPoints();                    // map frame, metres
    NavStatus getNavStatus();
    FaceFrame getFaceFrame();
    VisionFaceData getVisionFace();                        // latest vision_face/{pose,detected,state} with their ages
    GestureState getGestureState();                        // latest vision/gesture (stabilized hand gesture)
    double getGestureAge();                                // s since the last vision/gesture message (1e9 if none yet)
    double getFaceAge();                                   // s since the last vision/faces message (1e9 if none yet)

    // true once reeman_bridge is matched in both directions (goal_pose/cancel -> it, reeman/goal_status <- it).
    // Messages published before that are silently dropped by DDS, so wait for it before the first goal.
    bool isBridgeConnected();

    // Goal acknowledgement from the bridge's safety gate (reeman/goal_status)
    void resetGoalAck();
    bool isGoalSent();
    std::string getGoalRejected();                         // "" or why the gate refused the goal

    // Interactive missions (web panel): mission/command (JSON), mission/button, mission/ui
    std::optional<std::string> popCommand();
    std::optional<std::string> popButton();
    void clearButtons();
    void publishVisionOrder(const std::string &text);      // /vision/order: RAISA-GO:VISION-FACE | -HAND | -PAUSE (vision_face)
    std::optional<std::string> popTrigger();               // vision_face/trigger events, e.g. "HAND:Kertas"
    void clearTriggers();
    void publishUi(const std::string &json);

    // Operator commands
    bool isStartRequested();
    void clearStartRequest();
    bool isStopRequested();
    void clearStopRequest();

    // Functions to publish messages
    void publishGoal(double x, double y, double yaw);      // goal in the map frame
    void publishCancel();
    void publishVelocity(double vx, double vth);           // cmd_vel pass-through (bridge clamps and has a watchdog)
    void publishVisionPause(bool paused);                  // vision_face autonomous: true = hold still (zero velocity), false = may drive
    void publishSay(const std::string &text);
    void publishState(const std::string &state);

private:
    // Callback functions to receive messages
    void pose_cb(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void laser_cb(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void nav_status_cb(const std_msgs::msg::String::SharedPtr msg);
    void goal_status_cb(const std_msgs::msg::String::SharedPtr msg);
    void faces_cb(const std_msgs::msg::String::SharedPtr msg);
    void gesture_cb(const std_msgs::msg::String::SharedPtr msg);
    void vf_pose_cb(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void vf_error_cb(const geometry_msgs::msg::Vector3Stamped::SharedPtr msg);
    void vf_detected_cb(const std_msgs::msg::Bool::SharedPtr msg);
    void vf_state_cb(const std_msgs::msg::String::SharedPtr msg);
    void command_cb(const std_msgs::msg::String::SharedPtr msg);
    void button_cb(const std_msgs::msg::String::SharedPtr msg);
    void trigger_cb(const std_msgs::msg::String::SharedPtr msg);
    void start_cb(const std_msgs::msg::Empty::SharedPtr msg);
    void stop_cb(const std_msgs::msg::Empty::SharedPtr msg);

    geometry_msgs::msg::PoseStamped curr_pose;
    double                          curr_yaw = 0.0;
    bool                            have_pose = false;
    std::vector<Vec2>               laser_points;
    NavStatus                       nav_status;
    FaceFrame                       faces;
    rclcpp::Time                    faces_rx{0, 0, RCL_ROS_TIME};
    bool                            have_faces = false;
    GestureState                    gesture;
    rclcpp::Time                    gesture_rx{0, 0, RCL_ROS_TIME};
    bool                            have_gesture = false;
    VisionFaceData                  vf;
    rclcpp::Time                    vf_pose_rx{0, 0, RCL_ROS_TIME}, vf_state_rx{0, 0, RCL_ROS_TIME}, vf_err_rx{0, 0, RCL_ROS_TIME};
    bool                            vf_err_seen = false;
    bool                            vf_pose_seen = false, vf_zero_pose = true, vf_detected_flag = false;
    std::deque<std::string>         commands, buttons, triggers;
    bool                            goal_sent = false;
    std::string                     goal_rejected;
    bool                            start_requested = false;
    bool                            stop_requested = false;

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr            cancel_pub;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr       vel_pub;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr             vf_pause_pub;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr           ui_pub;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr           say_pub;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr           vision_order_pub;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr           state_pub;

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr    laser_sub;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr            nav_status_sub;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr            goal_status_sub;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr            faces_sub;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr            gesture_sub;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr  vf_pose_sub;
    rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr vf_error_sub;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr              vf_detected_sub;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr            vf_state_sub;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr            command_sub, button_sub, trigger_sub;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr             start_sub;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr             stop_sub;
};

#endif
