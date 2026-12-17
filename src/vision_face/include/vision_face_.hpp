#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include "face_detector_.hpp"
#include "face_pose_.hpp"
#include "face_servo_.hpp"
#include "fast_servo_.hpp"
#include "face_tracker_.hpp"
#include "pose_history_.hpp"
#include "vision_gate_.hpp"
#include "vision_order_.hpp"
#include "hand_trigger_.hpp"

/// Haar-cascade face tracking for RAISA, laid out like vision_video:
///   camera / MJPEG url / video file / image topic -> Haar face detection -> tracker -> solvePnP pose
///   -> PoseStamped (+ error, detected, state) -> optional GStreamer stream, recording, window
///   autonomous:=true additionally drives the robot (cmd_vel) to keep face_dist from the face.
class VisionFaceNode : public rclcpp::Node
{
public:
  VisionFaceNode();
  ~VisionFaceNode() override;

private:
  // ── setup ───────────────────────────────────────────────────────────────────
  void setupCameraIntrinsics();
  void openInputSource();
  void grabLoop();
  void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg);
  void storeFrame(const cv::Mat & frame);

  // ── pose publishing (same topics idea as vision_video: zero pose = lost) ────
  void publishPose(const FacePose & pose, const rclcpp::Time & stamp);
  void publishLostPose();
  void publishState(const std::string & state);

  // ── display / stream / record ───────────────────────────────────────────────
  void updateFps();
  void drawFace(cv::Mat & frame, const std::optional<cv::Rect2d> & box, const std::optional<FacePose> & pose) const;
  void drawCrosshair(cv::Mat & frame) const;
  void displayFrame(cv::Mat & frame);
  bool ensureStreamWriter();
  void streamFrame(const cv::Mat & annotated);
  void undistortForStream(cv::Mat & img);
  void recordFrame(const cv::Mat & frame);

  // ── loops ───────────────────────────────────────────────────────────────────
  void processFrame();
  void controlLoop();
  bool forwardOk(double now, double face_z) const;
  std::optional<RecoveryTarget> recoveryTarget() const;
  bool stationaryAt(double t) const;
  void sendVelocity(double vx, double vth);
  void sendBaseTurn(double deg, double speed);   // bridge base_turn: the base turns by itself (x = 0 = stop)
  void sendBaseMove(double cm, double speed);    // bridge base_move
  void stopBase();                               // stop an in-flight base_turn / base_move, only if this node started one a moment ago
  void laserCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void robotPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  double nowSec() { return get_clock()->now().seconds(); }

  // ── parameters ──────────────────────────────────────────────────────────────
  bool autonomous_;
  std::string input_mode_, input_source_;
  bool mirrored_;
  double max_frame_age_s_, max_pose_age_s_;
  double process_hz_, control_hz_;
  int camera_width_, camera_height_, camera_fps_;
  std::string camera_fourcc_;
  DetectorParams detector_params_;
  TrackerParams tracker_params_;
  ServoParams servo_params_;
  FastParams fast_params_;
  bool base_cmd_ = true;                                      // servo_drive: base_cmd (base_turn / base_move, fast) | cmd_vel (pulses / raw speed)
  double last_base_cmd_time_ = -1e9;
  double face_width_m_, face_height_m_;
  std::string pose_frame_id_;
  double offset_x_m_, offset_y_m_, offset_z_m_;
  int crosshair_offset_x_px_, crosshair_offset_y_px_;
  // guard
  bool guard_enabled_;
  double guard_half_angle_deg_, guard_hard_stop_, guard_between_margin_, guard_laser_max_age_s_;
  std::string laser_topic_, robot_pose_topic_;
  // output
  bool show_window_;
  std::string window_name_;
  bool record_video_;
  std::string record_dir_;
  bool enable_stream_;
  std::string stream_host_;
  int stream_port_, stream_width_, stream_height_, stream_fps_, stream_bitrate_kbps_, stream_jpeg_quality_;
  std::string stream_codec_;
  bool stream_undistort_;
  double stream_undistort_alpha_;

  // ── state ───────────────────────────────────────────────────────────────────
  CameraModel camera_;
  std::unique_ptr<FaceDetector> detector_;
  FaceTracker tracker_;
  FaceServo servo_;
  FastServo fast_;
  PoseSmoother smoother_;
  double pose_ema_ = 0.5;
  std::optional<std::array<double, 2>> last_face_world_;     // last-seen face in the map frame (base pose at the frame + face pose)
  PoseHistory history_;                                       // base pose over time
  bool compensate_ = true;                                    // steer on the face's map position, not on the stale camera pose
  double world_ema_ = 0.35;                                   // averaging of the face's map position (1 = none)
  double latency_s_ = 0.15;                                   // camera + MJPEG delay on top of the frame read time
  double face_world_time_ = 0.0;                              // frame time of last_face_world_
  double face_y_ = 0.0;                                       // vertical offset (not compensated, nothing acts on it)
  cv::VideoCapture capture_;
  bool using_camera_device_ = false;
  std::thread grab_thread_;
  std::atomic<bool> running_{true};

  std::mutex frame_mutex_;
  cv::Mat latest_frame_;
  long frame_id_ = 0;
  double frame_time_ = 0.0;
  long last_processed_id_ = -1;

  std::optional<FacePose> pose_;
  double pose_time_ = 0.0;
  cv::Size frame_size_;
  std::string last_state_;
  bool moving_ = false;
  bool paused_ = false;                                       // vision_face/pause (the mission programs)
  // mode from the order topic (vision_order_.hpp): FACE (default) | HAND (classifier trigger only, never drives) | PAUSE (frames ignored)
  VisionMode mode_ = VisionMode::FACE;
  VisionMode after_hand_trigger_ = VisionMode::FACE;          // mode entered when the hand trigger fires
  HandTrigger hand_trigger_;
  double hand_frame_period_ = 0.1, last_hand_frame_ = -1e9;
  int hand_jpeg_quality_ = 80;
  void setMode(VisionMode m, const std::string & why);
  void orderCallback(const std::string & text);
  void handCallback(const std::string & text);
  void publishHandFrame(const cv::Mat & frame, double t);
  void showModeFrame(const cv::Mat & frame, double t);        // preview window while the face pipeline is off (HAND / PAUSE)
  double mode_since_ = 0.0;                                   // when the current mode started
  HandReading last_hand_;
  double last_hand_time_ = -1e9;
  VisionGate gate_;                                           // + navigation / text-command hold, see vision_gate_.hpp
  std::string gate_reason_;

  std::vector<std::pair<float, float>> laser_;
  double laser_time_ = 0.0;
  std::optional<std::array<double, 3>> robot_;

  cv::VideoWriter stream_writer_;
  bool stream_writer_initialized_ = false;
  std::string stream_active_codec_;
  std::chrono::steady_clock::time_point last_stream_write_{};
  cv::Mat stream_map1_, stream_map2_;
  cv::Size stream_map_size_;
  cv::VideoWriter record_writer_;
  bool record_failed_ = false;

  std::chrono::steady_clock::time_point fps_window_start_;
  std::size_t frames_in_window_ = 0;
  double fps_ = 0.0;

  // ── ROS interfaces ──────────────────────────────────────────────────────────
  rclcpp::TimerBase::SharedPtr process_timer_, control_timer_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr error_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr detected_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr turn_pub_, move_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr laser_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr robot_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pause_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_, nav_status_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr gate_pub_, mode_pub_, trigger_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr hand_frame_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr order_sub_, hand_sub_;
};
