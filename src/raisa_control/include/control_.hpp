#ifndef CONTROL___HPP
#define CONTROL___HPP

#include <rclcpp/rclcpp.hpp>
#include <functional>
#include <string>
#include "math_.hpp"
#include "nav_monitor_.hpp"
#include "fusion_.hpp"
#include "servo_.hpp"
#include "vision_.hpp"
#include "raisa_controller_.hpp"

#define RATE 10.0

// parameters of centeringFace(), all read from config.yaml in the mission program
struct FaceParams {
    ServoParams servo;                 // servo.* : gains, target distance (1.0 m), limits
    CameraParams camera;               // camera.*: field of view, face height
    std::string source = "vision_face";  // "vision_face": read vision_face/{pose,detected,state} (src/vision_face) | "faces": raisa-vision JSON on vision/faces
    double vf_state_fresh_s = 1.0;     // vision_face/state older than this = vision_face is not running / not driving
    double center_tol_deg = 5.0;       // centred = |horizontal bearing of the face| below this (the vertical offset is ignored)
    double dist_tol_m = 0.08;          // distance aligned = within this of vision_face's face_dist
    bool accept_closer = true;         // a face nearer than face_dist counts as aligned (the base never reverses)
    double vf_pose_fresh_s = 0.5;      // vision_face/pose older than this counts as "no face"
    std::string servo_mode = "goal";   // "goal": look-and-move with nav goals (default) | "cmd_vel": continuous /cmd/speed
    bool allow_cmd_vel = false;        // cmd_vel mode must be switched on explicitly (never tested on the real base)
    double min_conf = 0.5;             // faces below this confidence are ignored
    double face_fresh_s = 0.5;         // a face message older than this counts as "no face"
    bool use_lidar_range = true;       // range from the lidar at the face bearing (face size as fallback)
    double range_tol_deg = 6.0;        // lidar window around the face bearing
    double range_rel_tol = 0.4;        // lidar range accepted only if within max(abs, rel * face-size range) of the face-size range
    double range_abs_tol = 0.5;
    double cone_deg = 20.0;            // free-space cone ahead
    double goal_period = 2.0;          // goal mode: minimum seconds between servo goals
    double min_goal_turn_deg = 5.0;    // goal mode: smaller corrections are not sent
    double max_goal_step = 1.0;        // goal mode: longest approach step (m)
};

bool waitForPose(const std::shared_ptr<RaisaController>&node, rclcpp::Rate &rate, float timeout);
    /**
     * Wait until the first pose from reeman_bridge (reeman/pose) has arrived.
     *
     * parameters:
     * - node: shared pointer to the RaisaController node instance.
     * - rate: reference to the rclcpp::Rate object for controlling the loop rate.
     * - timeout: seconds to wait, 0 = wait forever.
     *
     * returns:
     * - true if a pose arrived, false on timeout or shutdown.
     */

bool waitForStart(const std::shared_ptr<RaisaController>&node, rclcpp::Rate &rate);
    /**
     * Block until the operator sends /mission/start (script/mission_start.sh --yes). The robot is shared and the
     * mission moves the real base, so it never starts on its own. A /mission/stop while waiting is ignored.
     *
     * returns:
     * - true when started, false on shutdown.
     */

bool moveTo(const std::shared_ptr<RaisaController>&node, rclcpp::Rate &rate, float x, float y, float z, const NavMonitorParams &nav,
            const std::function<void(const NavStatus&)> &tick = nullptr);
    /**
     * Move the robot to a point in the map frame and wait until it arrives. The goal goes through reeman_bridge, so
     * the safety gate applies (e-stop, navigation mode, goal on free map space); a refused goal fails here.
     *
     * parameters:
     * - node: shared pointer to the RaisaController node instance.
     * - rate: reference to the rclcpp::Rate object for controlling the loop rate.
     * - x: target x in the map frame (m).
     * - y: target y in the map frame (m).
     * - z: final heading in the map frame (rad).
     * - nav: arrive_dist (m), start_timeout (s, also the wait for the bridge's acknowledgement), goal_timeout (s).
     *
     * If the robot is already at the target (0.15 m, 0.2 rad) it returns true without sending anything.
     * It first waits (up to nav.start_timeout) until reeman_bridge is connected, because a goal published before
     * DDS has matched the bridge is dropped without any error (also fails fast if the ROS_DOMAIN_ID is wrong).
     *
     * - tick: optional, called every loop while the base is moving (the interactive missions use it to update the screen).
     *
     * returns:
     * - true if it arrived, false if the bridge was not found, the goal was refused, the base failed or stopped it,
     *   it timed out, or /mission/stop was received (the Reeman goal is cancelled in every failure case).
     */

std::string waitForButton(const std::shared_ptr<RaisaController>&node, rclcpp::Rate &rate, const std::vector<std::string> &accept, double timeout,
                          const std::function<void(double)> &tick = nullptr);
    /**
     * Wait for a button from the kiosk page (mission/button). Buttons not in `accept` are ignored (a double tap or a button from an old
     * screen does nothing). "cancel" is always accepted, and /mission/stop counts as "cancel".
     *
     * - tick: optional, called every loop with the seconds left (timeout > 0), to keep the screen updated.
     *
     * returns: the accepted button id, "cancel", "" on timeout, or "" when ROS is shutting down.
     */

bool centeringFace(const std::shared_ptr<RaisaController>&node, rclcpp::Rate &rate, const FaceParams &fp, float timeout, float hold_time,
                   const std::function<void()> &tick = nullptr);
    /**
     * Face engagement. With fp.source = "vision_face" (default) it reads the `vision_face` package:
     *  - vision_face autonomous (default): vision_face itself aligns and approaches (face_dist in its vision_config.yaml). This function
     *    only un-pauses it (vision_face/pause=false), publishes NOTHING that drives the base, and waits until its state is ON_TARGET with a
     *    fresh face pose for hold_time. vision_face is paused again on every exit, so it never drives during moveTo().
     *  - vision_face pose-only (state DETECTED / NO_FACE): the face pose is read and servoed here with the fp.servo/servo_mode logic below
     *    (bearing = atan2(-x, z), range = z).
     * With fp.source = "faces" the old raisa-vision pixel boxes are used (the logic below).
     *
     * Visual servoing (own servo): turn until the face is centred, then approach until it is
     * fp.servo.target_dist (1.0 m) away, and hold there for hold_time seconds. Range comes from the lidar at the
     * face bearing when it agrees with the face-size range, otherwise from the face size. It never drives with
     * less than fp.servo.min_free metres of free lidar space ahead and never reverses.
     *
     * parameters:
     * - node: shared pointer to the RaisaController node instance.
     * - rate: reference to the rclcpp::Rate object for controlling the loop rate.
     * - fp: servo, camera and sensor-fusion parameters.
     * - timeout: seconds before giving up if no face was engaged.
     * - hold_time: seconds to stay engaged before the function returns.
     * - tick: optional, called every loop (the interactive missions keep their kiosk screen alive with it).
     *
     * returns:
     * - true if a face was engaged for hold_time, false on timeout or /mission/stop.
     */

void wait(const std::shared_ptr<RaisaController>&node, rclcpp::Rate &rate, float seconds);
    /**
     * Stand still for a number of seconds (keeps spinning the node).
     */

void say(const std::shared_ptr<RaisaController>&node, const std::string &text);
    /**
     * Log a line and publish it on mission/say (for the UI / speech on the robot).
     */

void stopRobot(const std::shared_ptr<RaisaController>&node);
    /**
     * Cancel the Reeman goal and send a zero velocity.
     */

#endif
