#include "vision_face_.hpp"

#include <algorithm>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <sstream>

#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace
{
const std::vector<double> kDefaultMatrix = {712.9663024127308, 0.0, 499.3825459463081, 0.0, 713.9625163926592, 250.9558447798939,
                                            0.0, 0.0, 1.0};
const std::vector<double> kDefaultDist = {0.036949687792914326, 0.05051629195089432, 0.000900574106448432, 0.00833914564205936,
                                          -0.26889381179813177};
bool startsWith(const std::string & v, const std::string & p) { return v.rfind(p, 0) == 0; }
double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

// ── Constructor ────────────────────────────────────────────────────────────────

VisionFaceNode::VisionFaceNode()
: Node("vision_face_node"),
  fps_window_start_(std::chrono::steady_clock::now())
{
  autonomous_ = declare_parameter<bool>("autonomous", true);
  servo_params_.face_dist = declare_parameter<double>("face_dist", 0.5);

  input_mode_ = declare_parameter<std::string>("input_mode", "url");          // device | url | file | topic
  input_source_ = declare_parameter<std::string>("input_source", "http://127.0.0.1:8090/mjpeg");
  mirrored_ = declare_parameter<bool>("mirrored", true);
  max_frame_age_s_ = declare_parameter<double>("max_frame_age_s", 1.0);
  max_pose_age_s_ = declare_parameter<double>("max_pose_age_s", 1.0);
  process_hz_ = std::max(1.0, declare_parameter<double>("process_hz", 10.0));
  control_hz_ = std::max(1.0, declare_parameter<double>("control_hz", 20.0));
  camera_width_ = declare_parameter<int>("camera_width", 0);
  camera_height_ = declare_parameter<int>("camera_height", 0);
  camera_fps_ = declare_parameter<int>("camera_fps", 0);
  camera_fourcc_ = declare_parameter<std::string>("camera_fourcc", "");

  detector_params_.cascade = declare_parameter<std::string>("cascade", detector_params_.cascade);
  detector_params_.scale_factor = declare_parameter<double>("scale_factor", detector_params_.scale_factor);
  detector_params_.min_neighbors = declare_parameter<int>("min_neighbors", detector_params_.min_neighbors);
  detector_params_.min_size_px = declare_parameter<int>("min_size_px", detector_params_.min_size_px);
  detector_params_.detect_width = declare_parameter<int>("detect_width", detector_params_.detect_width);
  tracker_params_.gate = declare_parameter<double>("track_gate", tracker_params_.gate);
  tracker_params_.min_scale = declare_parameter<double>("track_min_scale", tracker_params_.min_scale);
  tracker_params_.max_scale = declare_parameter<double>("track_max_scale", tracker_params_.max_scale);
  tracker_params_.ema = declare_parameter<double>("track_ema", tracker_params_.ema);
  tracker_params_.hold_s = declare_parameter<double>("track_hold_s", tracker_params_.hold_s);

  face_width_m_ = declare_parameter<double>("object_width_m", 0.15);
  face_height_m_ = declare_parameter<double>("object_height_m", 0.15);
  pose_frame_id_ = declare_parameter<std::string>("pose_frame_id", "camera_optical");
  offset_x_m_ = declare_parameter<double>("offset_x_m", 0.0);
  offset_y_m_ = declare_parameter<double>("offset_y_m", 0.0);
  offset_z_m_ = declare_parameter<double>("offset_z_m", 0.0);
  crosshair_offset_x_px_ = declare_parameter<int>("crosshair_offset_x_px", 0);
  crosshair_offset_y_px_ = declare_parameter<int>("crosshair_offset_y_px", 0);

  ServoParams & sp = servo_params_;
  sp.dist_tol = declare_parameter<double>("servo_dist_tol", sp.dist_tol);
  sp.deadband_deg = declare_parameter<double>("servo_deadband_deg", sp.deadband_deg);
  sp.turn_cmd = declare_parameter<double>("servo_turn_cmd", sp.turn_cmd);
  sp.turn_offset = declare_parameter<double>("servo_turn_offset", sp.turn_offset);
  sp.turn_rate = declare_parameter<double>("servo_turn_rate", sp.turn_rate);
  sp.turn_gain = declare_parameter<double>("servo_turn_gain", sp.turn_gain);
  sp.turn_min_pulse = declare_parameter<double>("servo_turn_min_pulse", sp.turn_min_pulse);
  sp.turn_max_pulse = declare_parameter<double>("servo_turn_max_pulse", sp.turn_max_pulse);
  sp.fwd_enabled = declare_parameter<bool>("servo_fwd_enabled", sp.fwd_enabled);
  sp.fwd_raw = declare_parameter<std::string>("servo_fwd_mode", "raw") != "pulse";
  sp.kp_dist = declare_parameter<double>("servo_kp_dist", sp.kp_dist);
  sp.max_vx = declare_parameter<double>("servo_max_vx", sp.max_vx);
  sp.max_accel_vx = declare_parameter<double>("servo_max_accel_vx", sp.max_accel_vx);
  sp.fwd_cmd = declare_parameter<double>("servo_fwd_cmd", sp.fwd_cmd);
  sp.fwd_offset = declare_parameter<double>("servo_fwd_offset", sp.fwd_offset);
  sp.fwd_rate = declare_parameter<double>("servo_fwd_rate", sp.fwd_rate);
  sp.fwd_gain = declare_parameter<double>("servo_fwd_gain", sp.fwd_gain);
  sp.fwd_min_pulse = declare_parameter<double>("servo_fwd_min_pulse", sp.fwd_min_pulse);
  sp.fwd_max_pulse = declare_parameter<double>("servo_fwd_max_pulse", sp.fwd_max_pulse);
  sp.drive_cone_deg = declare_parameter<double>("servo_drive_cone_deg", sp.drive_cone_deg);
  sp.settle_s = declare_parameter<double>("servo_settle_s", sp.settle_s);
  sp.lost_timeout = declare_parameter<double>("servo_lost_timeout", sp.lost_timeout);
  sp.recovery = declare_parameter<bool>("recovery", sp.recovery);
  sp.recovery_timeout = declare_parameter<double>("recovery_timeout", sp.recovery_timeout);
  base_cmd_ = declare_parameter<std::string>("servo_drive", "base_cmd") != "cmd_vel";
  FastParams & fp = fast_params_;
  fp.dist_tol = declare_parameter<double>("fast_dist_tol", fp.dist_tol);
  fp.deadband_deg = declare_parameter<double>("fast_deadband_deg", fp.deadband_deg);
  fp.drive_cone_deg = declare_parameter<double>("fast_drive_cone_deg", fp.drive_cone_deg);
  fp.fwd_enabled = declare_parameter<bool>("fast_fwd_enabled", fp.fwd_enabled);
  fp.turn_slow = declare_parameter<double>("fast_turn_slow", fp.turn_slow);
  fp.turn_fast = declare_parameter<double>("fast_turn_fast", fp.turn_fast);
  fp.fast_turn_above_deg = declare_parameter<double>("fast_turn_fast_above_deg", fp.fast_turn_above_deg);
  fp.min_turn_cmd_deg = declare_parameter<double>("fast_min_turn_cmd_deg", fp.min_turn_cmd_deg);
  fp.max_turn_cmd_deg = declare_parameter<double>("fast_max_turn_cmd_deg", fp.max_turn_cmd_deg);
  {
    const auto to_table = [](const std::vector<double> & v, std::vector<std::pair<double, double>> & out) {
      if (v.size() < 4 || v.size() % 2 != 0) return;             // flat {speed, overshoot, speed, overshoot, ...}
      out.clear();
      for (size_t i = 0; i + 1 < v.size(); i += 2) out.emplace_back(v[i], v[i + 1]);
    };
    to_table(declare_parameter<std::vector<double>>("fast_turn_overshoot_deg", {0.2, 3.2, 0.5, 9.1, 1.0, 21.0}), fp.turn_overshoot_deg);
    to_table(declare_parameter<std::vector<double>>("fast_move_overshoot_cm", {0.1, 3.4, 0.2, 7.3}), fp.move_overshoot_cm);
  }
  fp.move_slow = declare_parameter<double>("fast_move_slow", fp.move_slow);
  fp.move_fast = declare_parameter<double>("fast_move_fast", fp.move_fast);
  fp.fast_move_above_m = declare_parameter<double>("fast_move_fast_above_m", fp.fast_move_above_m);
  fp.min_move_cmd_cm = declare_parameter<double>("fast_min_move_cmd_cm", fp.min_move_cmd_cm);
  fp.max_move_cmd_cm = declare_parameter<double>("fast_max_move_cmd_cm", fp.max_move_cmd_cm);
  fp.busy_min_s = declare_parameter<double>("fast_busy_min_s", fp.busy_min_s);
  fp.lost_timeout = sp.lost_timeout;
  fp.recovery = sp.recovery;
  fp.recovery_timeout = sp.recovery_timeout;
  fp.face_dist = servo_params_.face_dist;
  guard_enabled_ = declare_parameter<bool>("guard_enabled", true);
  guard_half_angle_deg_ = declare_parameter<double>("guard_half_angle_deg", 15.0);
  guard_hard_stop_ = declare_parameter<double>("guard_hard_stop", 0.5);
  guard_between_margin_ = declare_parameter<double>("guard_between_margin", 0.35);
  guard_laser_max_age_s_ = declare_parameter<double>("guard_laser_max_age_s", 1.0);
  laser_topic_ = declare_parameter<std::string>("laser_topic", "reeman/laser_points");
  robot_pose_topic_ = declare_parameter<std::string>("robot_pose_topic", "reeman/pose");

  show_window_ = declare_parameter<bool>("show_window", false);
  window_name_ = declare_parameter<std::string>("window_name", "vision_face");
  record_video_ = declare_parameter<bool>("record_video", false);
  record_dir_ = declare_parameter<std::string>("record_dir", "video");
  enable_stream_ = declare_parameter<bool>("enable_stream", false);
  stream_host_ = declare_parameter<std::string>("stream_host", "192.168.200.159");
  stream_port_ = declare_parameter<int>("stream_port", 5000);
  stream_width_ = declare_parameter<int>("stream_width", 640);        // 0 = same as the camera
  stream_height_ = declare_parameter<int>("stream_height", 360);
  stream_fps_ = declare_parameter<int>("stream_fps", 15);
  stream_bitrate_kbps_ = declare_parameter<int>("stream_bitrate_kbps", 2000);
  stream_codec_ = declare_parameter<std::string>("stream_codec", "auto");
  stream_jpeg_quality_ = declare_parameter<int>("stream_jpeg_quality", 70);
  stream_undistort_ = declare_parameter<bool>("stream_undistort", false);
  stream_undistort_alpha_ = declare_parameter<double>("stream_undistort_alpha", 1.0);

  setupCameraIntrinsics();
  cv::setNumThreads(declare_parameter<int>("cv_threads", 1));       // OpenCV otherwise takes every core of a shared NUC

  detector_ = std::make_unique<FaceDetector>(detector_params_);     // throws if the cascade is missing
  tracker_ = FaceTracker(tracker_params_);
  servo_ = FaceServo(servo_params_);
  fast_ = FastServo(fast_params_);
  smoother_ = PoseSmoother(pose_ema_);
  RCLCPP_INFO(get_logger(), "Haar cascade: %s", detector_->cascadePath().c_str());

  pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("vision_face/pose", 10);
  error_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>("vision_face/error", 10);
  detected_pub_ = create_publisher<std_msgs::msg::Bool>("vision_face/detected", 10);
  state_pub_ = create_publisher<std_msgs::msg::String>("vision_face/state", 10);
  {
    // orders (vision_geo style) + the hand classifier trigger, see vision_order_.hpp / hand_trigger_.hpp
    auto mode_of = [](const std::string & s, VisionMode d) {
      const VisionOrder o = parseVisionOrder("VISION:" + s);
      return o.kind == VisionOrder::Kind::SET ? o.mode : d;
    };
    mode_ = mode_of(declare_parameter<std::string>("start_mode", "FACE"), VisionMode::FACE);
    after_hand_trigger_ = mode_of(declare_parameter<std::string>("hand_trigger_to", "FACE"), VisionMode::FACE);
    HandTriggerParams hp;
    hp.target = declare_parameter<std::string>("hand_target", hp.target);
    hp.min_conf = declare_parameter<double>("hand_min_conf", hp.min_conf);
    hp.hold_s = declare_parameter<double>("hand_hold_s", hp.hold_s);
    hp.max_gap_s = declare_parameter<double>("hand_max_gap_s", hp.max_gap_s);
    hp.cooldown_s = declare_parameter<double>("hand_cooldown_s", hp.cooldown_s);
    hand_trigger_ = HandTrigger(hp);
    hand_frame_period_ = 1.0 / std::max(1.0, declare_parameter<double>("hand_frame_hz", 10.0));
    hand_jpeg_quality_ = declare_parameter<int>("hand_jpeg_quality", 80);
    mode_pub_ = create_publisher<std_msgs::msg::String>("vision_face/mode", rclcpp::QoS(1).transient_local());
    trigger_pub_ = create_publisher<std_msgs::msg::String>("vision_face/trigger", 10);
    hand_frame_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>("vision_face/hand_frame", rclcpp::SensorDataQoS());
    order_sub_ = create_subscription<std_msgs::msg::String>(declare_parameter<std::string>("order_topic", "/vision/order"), 10,
      [this](const std_msgs::msg::String::SharedPtr m) { orderCallback(m->data); });
    hand_sub_ = create_subscription<std_msgs::msg::String>("vision_face/hand", 10,
      [this](const std_msgs::msg::String::SharedPtr m) { handCallback(m->data); });
    std_msgs::msg::String ms; ms.data = visionModeName(mode_); mode_pub_->publish(ms);
    mode_since_ = nowSec();
    RCLCPP_INFO(get_logger(), "mode %s (orders on %s: RAISA-GO:VISION-FACE | -HAND | -PAUSE), hand trigger: class %s >= %.2f for %.1f s -> %s",
      visionModeName(mode_), get_parameter("order_topic").as_string().c_str(), hp.target.c_str(), hp.min_conf, hp.hold_s, visionModeName(after_hand_trigger_));
  }
  if (autonomous_) {
    if (base_cmd_) {
      turn_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>("base_turn", 10);
      move_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>("base_move", 10);
    } else {
      vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    }
    laser_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      laser_topic_, rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::PointCloud2::SharedPtr m) { laserCallback(m); });
    robot_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      robot_pose_topic_, 10, [this](const geometry_msgs::msg::PoseStamped::SharedPtr m) { robotPoseCallback(m); });
    pause_sub_ = create_subscription<std_msgs::msg::Bool>("vision_face/pause", 10, [this](const std_msgs::msg::Bool::SharedPtr m) {
      const bool was_paused = paused_;
      paused_ = m->data;
      if (paused_ && !was_paused) {                              // only on the change: repeated pause messages must not touch a running navigation goal
        if (gate_.navHold(nowSec())) { /* the base is navigating: a stop command would interrupt it */ }
        else if (base_cmd_) stopBase(); else sendVelocity(0.0, 0.0);
        RCLCPP_WARN(get_logger(), "paused: base stopped");
      } else if (!paused_ && was_paused) {
        RCLCPP_INFO(get_logger(), "resumed");
      }
    });
    {
      GateParams gp;
      gp.nav_gate = declare_parameter<bool>("nav_gate", gp.nav_gate);
      gp.release_delay_s = declare_parameter<double>("nav_release_delay_s", gp.release_delay_s);
      gp.start_grace_s = declare_parameter<double>("nav_start_grace_s", gp.start_grace_s);
      gp.max_hold_s = declare_parameter<double>("nav_max_hold_s", gp.max_hold_s);
      gp.status_stale_s = declare_parameter<double>("nav_status_stale_s", gp.status_stale_s);
      gate_ = VisionGate(gp);
      // text command: "NAV-GO:VISION-PAUSE" holds the vision, "NAV-DONE:VISION-RESUME" lets it work again
      command_sub_ = create_subscription<std_msgs::msg::String>("vision_face/command", 10, [this](const std_msgs::msg::String::SharedPtr m) {
        const GateCmd c = VisionGate::parseCommand(m->data);
        gate_.onCommand(c);
        if (c != GateCmd::NONE) RCLCPP_WARN(get_logger(), "command '%s' -> %s", m->data.c_str(), c == GateCmd::PAUSE ? "VISION PAUSE" : "VISION RESUME");
      });
      // a goal sent to the base holds the vision at once; the nav status says when it is over
      goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        declare_parameter<std::string>("goal_topic", "goal_pose"), 10, [this](const geometry_msgs::msg::PoseStamped::SharedPtr) { gate_.onGoal(nowSec()); });
      nav_status_sub_ = create_subscription<std_msgs::msg::String>(
        declare_parameter<std::string>("nav_status_topic", "reeman/nav_status"), 10, [this](const std_msgs::msg::String::SharedPtr m) {
          const int res = VisionGate::parseRes(m->data);
          if (res >= 0) gate_.onNavStatus(res, nowSec());
        });
      gate_pub_ = create_publisher<std_msgs::msg::String>("vision_face/gate", 10);
    }
    control_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / control_hz_), std::bind(&VisionFaceNode::controlLoop, this));
  }

  if (input_mode_ == "topic") {
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      input_source_, rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::Image::SharedPtr m) { imageCallback(m); });
    RCLCPP_INFO(get_logger(), "Subscribing to image topic: %s", input_source_.c_str());
  } else {
    openInputSource();
    grab_thread_ = std::thread(&VisionFaceNode::grabLoop, this);
  }
  process_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / process_hz_), std::bind(&VisionFaceNode::processFrame, this));

  if (show_window_) {
    try {
      cv::namedWindow(window_name_, cv::WINDOW_NORMAL);
    } catch (const cv::Exception & e) {
      show_window_ = false;
      RCLCPP_ERROR(get_logger(), "Failed to create window, display disabled: %s", e.what());
    }
  }

  RCLCPP_INFO(get_logger(), "vision_face: %s, source=%s (%s), mirrored=%d, camera %dx%d",
    autonomous_ ? (base_cmd_ ? "AUTONOMOUS (base_turn / base_move)" : "AUTONOMOUS (drives cmd_vel)") : "pose only", input_source_.c_str(), input_mode_.c_str(), mirrored_,
    camera_.calib_size.width, camera_.calib_size.height);
  if (autonomous_ && base_cmd_) {
    RCLCPP_INFO(get_logger(), "keeps face_dist=%.2f m with the base's own /cmd/turn + /cmd/move (base_turn, base_move), forward approach %s",
      servo_params_.face_dist, fast_params_.fwd_enabled ? "ON" : "OFF");
  } else if (autonomous_) {
    RCLCPP_INFO(get_logger(), "keeps face_dist=%.2f m, turn pulses (step-and-settle), forward approach %s", servo_params_.face_dist,
      servo_params_.fwd_enabled ? (servo_params_.fwd_raw ? "ON (raw proportional speed)" : "ON (pulses)") : "OFF");
  }
}

VisionFaceNode::~VisionFaceNode()
{
  running_ = false;
  if (vel_pub_) {
    try { sendVelocity(0.0, 0.0); } catch (...) {}      // never leave the robot with a stale command
  }
  if (turn_pub_) {
    try { stopBase(); } catch (...) {}
  }
  if (grab_thread_.joinable()) grab_thread_.join();
  if (stream_writer_.isOpened()) stream_writer_.release();
  if (record_writer_.isOpened()) record_writer_.release();
  if (show_window_) cv::destroyWindow(window_name_);
}

// ── Setup ──────────────────────────────────────────────────────────────────────

void VisionFaceNode::setupCameraIntrinsics()
{
  // calibration of the RAISA C922 at 960x540 (raisa_vision: ~/.ros/raisa_c922_calib.yaml, reprojection error 0.57 px)
  const auto m = declare_parameter<std::vector<double>>("camera_matrix", kDefaultMatrix);
  const auto d = declare_parameter<std::vector<double>>("distortion_coeffs", kDefaultDist);
  const int w = declare_parameter<int>("calib_width", 960);
  const int h = declare_parameter<int>("calib_height", 540);
  if (m.size() != 9) RCLCPP_WARN(get_logger(), "camera_matrix must have 9 values. Using identity.");
  if (d.size() < 5) RCLCPP_WARN(get_logger(), "distortion_coeffs must have at least 5 values.");
  camera_ = CameraModel::fromParams(m, d, cv::Size(w, h));
}

void VisionFaceNode::openInputSource()
{
  if (input_mode_ == "device") {
    const std::string idx = startsWith(input_source_, "/dev/video") ? input_source_.substr(std::string("/dev/video").size()) : input_source_;
    try {
      using_camera_device_ = capture_.open(std::stoi(idx), cv::CAP_V4L2);
    } catch (const std::exception &) {
      using_camera_device_ = false;
    }
  }
  if (!capture_.isOpened()) capture_.open(input_source_);           // url (MJPEG / RTSP) or file
  if (!capture_.isOpened()) {
    RCLCPP_WARN(get_logger(), "cannot open %s yet, will keep retrying", input_source_.c_str());
    return;
  }
  if (using_camera_device_) {
    if (camera_fourcc_.size() == 4) {
      capture_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc(camera_fourcc_[0], camera_fourcc_[1], camera_fourcc_[2], camera_fourcc_[3]));
    }
    if (camera_width_ > 0 && camera_height_ > 0) {
      capture_.set(cv::CAP_PROP_FRAME_WIDTH, camera_width_);
      capture_.set(cv::CAP_PROP_FRAME_HEIGHT, camera_height_);
    }
    if (camera_fps_ > 0) capture_.set(cv::CAP_PROP_FPS, camera_fps_);
  }
  RCLCPP_INFO(get_logger(), "Input %s: %s (%.0fx%.0f)", input_mode_.c_str(), input_source_.c_str(),
    capture_.get(cv::CAP_PROP_FRAME_WIDTH), capture_.get(cv::CAP_PROP_FRAME_HEIGHT));
}

// Background reader: keeps only the NEWEST frame, so detection never works on a backlog (an MJPEG url queues frames).
// Reconnects when the stream drops; a video file loops (paced at its fps).
void VisionFaceNode::grabLoop()
{
  while (running_) {
    if (!capture_.isOpened()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      capture_.open(input_source_);
      continue;
    }
    cv::Mat frame;
    if (!capture_.read(frame) || frame.empty()) {
      if (input_mode_ == "file") capture_.set(cv::CAP_PROP_POS_FRAMES, 0);
      else capture_.release();
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
      continue;
    }
    storeFrame(frame);
    if (input_mode_ == "file") {
      const double fps = capture_.get(cv::CAP_PROP_FPS);
      std::this_thread::sleep_for(std::chrono::duration<double>(1.0 / (fps > 1.0 ? fps : 30.0)));
    }
  }
}

void VisionFaceNode::storeFrame(const cv::Mat & frame)
{
  std::lock_guard<std::mutex> lock(frame_mutex_);
  latest_frame_ = frame;
  frame_time_ = nowSec();
  ++frame_id_;
}

void VisionFaceNode::imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
{
  const int type = (msg->encoding == "mono8") ? CV_8UC1 : CV_8UC3;
  if (msg->encoding != "bgr8" && msg->encoding != "rgb8" && msg->encoding != "mono8") {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "unsupported image encoding: %s", msg->encoding.c_str());
    return;
  }
  cv::Mat view(static_cast<int>(msg->height), static_cast<int>(msg->width), type, msg->data.data(), msg->step);
  cv::Mat bgr;
  if (msg->encoding == "rgb8") cv::cvtColor(view, bgr, cv::COLOR_RGB2BGR);
  else if (msg->encoding == "mono8") cv::cvtColor(view, bgr, cv::COLOR_GRAY2BGR);
  else bgr = view.clone();
  storeFrame(bgr);
}

// ── Callbacks (autonomous) ─────────────────────────────────────────────────────

void VisionFaceNode::laserCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  std::vector<std::pair<float, float>> pts;
  pts.reserve(msg->width * msg->height);
  try {
    sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x"), iy(*msg, "y");
    for (; ix != ix.end(); ++ix, ++iy) {
      if (std::isfinite(*ix) && std::isfinite(*iy)) pts.emplace_back(*ix, *iy);
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "laser cloud without x/y floats: %s", e.what());
    return;
  }
  laser_ = std::move(pts);
  laser_time_ = nowSec();
}

void VisionFaceNode::robotPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  robot_ = std::array<double, 3>{msg->pose.position.x, msg->pose.position.y, yawOf(msg->pose.orientation)};
  const double st = rclcpp::Time(msg->header.stamp).seconds();
  history_.push(st > 0.0 ? st : nowSec(), (*robot_)[0], (*robot_)[1], (*robot_)[2]);
}

// ── Publishing ─────────────────────────────────────────────────────────────────

void VisionFaceNode::publishPose(const FacePose & p, const rclcpp::Time & stamp)
{
  const cv::Point2d shift = crosshairShift(camera_, frame_size_, crosshair_offset_x_px_, crosshair_offset_y_px_, p.z);
  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = pose_frame_id_;
  msg.pose.position.x = p.x - shift.x + offset_x_m_;
  msg.pose.position.y = p.y - shift.y + offset_y_m_;
  msg.pose.position.z = p.z + offset_z_m_;
  msg.pose.orientation.w = 1.0;                       // a Haar box carries no face orientation
  pose_pub_->publish(msg);

  geometry_msgs::msg::Vector3Stamped e;
  e.header = msg.header;
  e.vector.x = msg.pose.position.x;
  e.vector.y = msg.pose.position.y;
  e.vector.z = msg.pose.position.z - servo_params_.face_dist;
  error_pub_->publish(e);
  std_msgs::msg::Bool d;
  d.data = true;
  detected_pub_->publish(d);
}

void VisionFaceNode::publishLostPose()
{
  geometry_msgs::msg::PoseStamped msg;           // all zeros = no face, like vision_video
  msg.header.stamp = now();
  msg.header.frame_id = pose_frame_id_;
  msg.pose.orientation.w = 1.0;
  pose_pub_->publish(msg);
  std_msgs::msg::Bool d;
  d.data = false;
  detected_pub_->publish(d);
}

void VisionFaceNode::setMode(VisionMode m, const std::string & why)
{
  if (m == mode_) return;
  const VisionMode old = mode_;
  mode_ = m;
  mode_since_ = nowSec();
  hand_trigger_.reset();
  pose_.reset();
  RCLCPP_WARN(get_logger(), "mode %s -> %s (%s)", visionModeName(old), visionModeName(m), why.c_str());
  std_msgs::msg::String s;
  s.data = visionModeName(m);
  mode_pub_->publish(s);
  if (old == VisionMode::FACE && autonomous_ && !gate_.navHold(nowSec())) {     // leaving the face servoing: the base must not keep a pulse
    if (turn_pub_) stopBase(); else if (vel_pub_) sendVelocity(0.0, 0.0);
  }
}

void VisionFaceNode::orderCallback(const std::string & text)
{
  const VisionOrder o = parseVisionOrder(text);
  if (o.kind == VisionOrder::Kind::SET) setMode(o.mode, "order " + text);
  else if (o.kind == VisionOrder::Kind::START && mode_ == VisionMode::PAUSE) setMode(VisionMode::FACE, "order " + text);   // running: ignored
}

void VisionFaceNode::handCallback(const std::string & text)
{
  if (mode_ != VisionMode::HAND) return;                       // the classifier only counts while we look for it
  const HandReading r = parseHandJson(text);
  if (r.ok) { last_hand_ = r; last_hand_time_ = nowSec(); }
  if (!hand_trigger_.step(r, nowSec())) return;
  RCLCPP_WARN(get_logger(), "HAND TRIGGER: %s (%.2f) held -> %s", r.label.c_str(), r.confidence, visionModeName(after_hand_trigger_));
  std_msgs::msg::String t;
  t.data = "HAND:" + r.label;
  trigger_pub_->publish(t);
  setMode(after_hand_trigger_, "hand trigger");
}

void VisionFaceNode::publishHandFrame(const cv::Mat & frame, double t)
{
  if (t - last_hand_frame_ < hand_frame_period_ || hand_frame_pub_->get_subscription_count() == 0) return;
  last_hand_frame_ = t;
  sensor_msgs::msg::CompressedImage m;
  m.header.stamp = now();
  m.format = "jpeg";
  cv::imencode(".jpg", frame, m.data, {cv::IMWRITE_JPEG_QUALITY, hand_jpeg_quality_});
  hand_frame_pub_->publish(m);
}

void VisionFaceNode::showModeFrame(const cv::Mat & frame, double t)
{
  if (!show_window_) return;
  cv::Mat img = frame.clone();
  if (mirrored_) cv::flip(img, img, 1);
  const bool hand = mode_ == VisionMode::HAND;
  const bool fresh = t - last_hand_time_ < 1.0;
  std::string line1 = hand ? "HAND mode: show Kertas (open palm) to trigger" : "PAUSED (RAISA-GO:VISION-FACE to resume)";
  std::string line2;
  if (hand) {
    if (!fresh) line2 = "no reading from vision_hand (is hand_node running, same ROS_DOMAIN_ID?)";
    else if (!last_hand_.present) line2 = "no hand";
    else {
      char b[96];
      std::snprintf(b, sizeof b, "%s %.0f%%  hold %.1f s", last_hand_.label.c_str(), last_hand_.confidence * 100.0, hand_trigger_.heldFor(t));
      line2 = b;
    }
  }
  if (!hand) img *= 0.4;
  cv::putText(img, line1, {16, 34}, cv::FONT_HERSHEY_SIMPLEX, 0.8, {0, 255, 255}, 2);
  if (!line2.empty()) cv::putText(img, line2, {16, 70}, cv::FONT_HERSHEY_SIMPLEX, 0.8, fresh ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255), 2);
  displayFrame(img);
}

void VisionFaceNode::publishState(const std::string & state)
{
  if (state != last_state_) {
    last_state_ = state;
    RCLCPP_INFO(get_logger(), "state: %s", state.c_str());
  }
  std_msgs::msg::String s;
  s.data = state;
  state_pub_->publish(s);
}

// ── Core loop ──────────────────────────────────────────────────────────────────

void VisionFaceNode::processFrame()
{
  cv::Mat frame;
  double ftime = 0.0;
  long fid = 0;
  {
    std::lock_guard<std::mutex> lock(frame_mutex_);
    fid = frame_id_;
    ftime = frame_time_;
    if (!latest_frame_.empty() && fid != last_processed_id_) frame = latest_frame_.clone();
  }
  const double now_s = nowSec();
  if (mode_ == VisionMode::PAUSE) {                            // nothing is detected, nothing is processed, the output reads "no face"
    pose_.reset();
    publishLostPose();
    publishState("PAUSED");
    if (!frame.empty()) { last_processed_id_ = fid; showModeFrame(frame, now_s); }
    return;
  }
  if (mode_ == VisionMode::HAND) {                             // the face pipeline is off: frames go to the hand classifier (vision_hand)
    pose_.reset();
    publishLostPose();
    publishState("HAND_WAIT");
    hand_trigger_.expire(now_s);
    if (!frame.empty()) { last_processed_id_ = fid; publishHandFrame(frame, now_s); showModeFrame(frame, now_s); }
    if (now_s - mode_since_ < 10.0) {}                         // vision_hand needs a few seconds to load MediaPipe and the model: no complaints yet
    else if (hand_frame_pub_->get_subscription_count() == 0)
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "HAND mode: nobody subscribes to vision_face/hand_frame, start vision_hand hand_node (same ROS_DOMAIN_ID)");
    else if (now_s - last_hand_time_ > 3.0)
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "HAND mode: no reading on vision_face/hand for 3 s (hand_node subscribed but silent: see its log)");
    return;
  }
  if (frame.empty()) {
    if (fid == 0 || now_s - ftime > max_frame_age_s_) {        // no camera / stale stream: no face
      pose_.reset();
      publishLostPose();
      if (!autonomous_) publishState("NO_FACE");
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no frame from %s", input_source_.c_str());
    }
    return;
  }
  last_processed_id_ = fid;

  recordFrame(frame);                                          // raw, before anything is drawn or flipped
  if (mirrored_) cv::flip(frame, frame, 1);
  frame_size_ = frame.size();

  const auto box = tracker_.update(detector_->detect(frame), ftime);
  std::optional<FacePose> pose;
  if (box) pose = solveFacePose(*box, camera_, frame_size_, face_width_m_, face_height_m_);
  if (pose) pose = smoother_.update(*pose); else if (ftime - pose_time_ > 0.5) smoother_.reset();
  updateFps();

  if (pose) {
    pose_ = pose;
    pose_time_ = ftime;
    if (const auto base = history_.at(ftime - latency_s_); base && (!last_face_world_ || stationaryAt(ftime - latency_s_))) {
      // anchor the face to the map at the moment the frame was taken (only from frames taken while the base stood still:
      // a rotating base blurs the picture and its yaw is least accurate then)
      const auto w = toMapFrame(pose->z, -pose->x, *base);
      // average the map position over measurements (noise averages out only now that it does not move with the robot);
      // a big jump (another person, a re-lock) replaces it instead of being blended
      if (last_face_world_ && ftime - face_world_time_ < 1.0 &&
          std::hypot(w[0] - (*last_face_world_)[0], w[1] - (*last_face_world_)[1]) < 0.5) {
        (*last_face_world_)[0] += world_ema_ * (w[0] - (*last_face_world_)[0]);
        (*last_face_world_)[1] += world_ema_ * (w[1] - (*last_face_world_)[1]);
      } else {
        last_face_world_ = w;
      }
      face_world_time_ = ftime;
      face_y_ = pose->y;
    }
    publishPose(*pose, rclcpp::Time(static_cast<int64_t>(ftime * 1e9), get_clock()->get_clock_type()));
    if (!autonomous_) publishState("DETECTED");
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "FPS=%.1f | face x=%+.2f y=%+.2f z=%.2f m, bearing=%+.1f deg",
      fps_, pose->x, pose->y, pose->z, pose->bearing() * 180.0 / M_PI);
  } else {
    pose_.reset();
    publishLostPose();
    if (!autonomous_) publishState("NO_FACE");
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "FPS=%.1f | no face", fps_);
  }

  if ((enable_stream_ || show_window_) ) {
    cv::Mat annotated = frame.clone();
    drawFace(annotated, pose ? box : std::nullopt, pose);
    if (enable_stream_) streamFrame(annotated);
    displayFrame(annotated);
  }
}

// ── Control (autonomous) ───────────────────────────────────────────────────────

bool VisionFaceNode::forwardOk(double now_s, double face_z) const
{
  if (!guard_enabled_) return true;
  if (!robot_ || laser_.empty() || now_s - laser_time_ > guard_laser_max_age_s_) return false;     // fail safe
  const double obstacle = nearestInCone(laser_, (*robot_)[0], (*robot_)[1], (*robot_)[2], guard_half_angle_deg_ * M_PI / 180.0);
  return forwardAllowed(obstacle, face_z, guard_hard_stop_, guard_between_margin_);
}

// Where the last-seen face is now, in the robot frame, from its remembered map position and the CURRENT base pose.
std::optional<RecoveryTarget> VisionFaceNode::recoveryTarget() const
{
  if (!last_face_world_ || !robot_) return std::nullopt;
  const auto r = toRobotFrame((*last_face_world_)[0], (*last_face_world_)[1], *robot_);
  RecoveryTarget t;
  t.fwd = r[0];
  t.left = r[1];
  return t;
}

// The base is not turning: its yaw changed by less than ~0.3 deg over the 0.4 s before t.
bool VisionFaceNode::stationaryAt(double t) const
{
  const auto a = history_.at(t, 0.5), b = history_.at(t - 0.4, 0.5);
  if (!a || !b) return false;
  return std::fabs(std::atan2(std::sin((*a)[2] - (*b)[2]), std::cos((*a)[2] - (*b)[2]))) < 0.005 &&
         std::hypot((*a)[0] - (*b)[0], (*a)[1] - (*b)[1]) < 0.01;
}

void VisionFaceNode::controlLoop()
{
  const double t = nowSec();
  const bool hold = paused_ || mode_ != VisionMode::FACE || gate_.paused(t);                   // paused by a mission, held by a command or while the base navigates
  {
    const std::string why = paused_ ? "PAUSE" : mode_ != VisionMode::FACE ? "MODE" : gate_.reason(t);
    if (why != gate_reason_) {
      gate_reason_ = why;
      RCLCPP_INFO(get_logger(), "gate: %s", why.c_str());
      std_msgs::msg::String g; g.data = why; gate_pub_->publish(g);
    }
  }
  if (hold) {
    servo_.reset();
    fast_.reset();
    last_face_world_.reset();
    history_.clear();
  }
  // The face counts as visible for max_pose_age_s after its last detection. Its geometry comes from its fixed MAP position seen
  // from the CURRENT base pose, so a turn made since the picture was taken is already accounted for (the camera is ~0.3 s late).
  std::optional<FacePose> fresh;
  if (!hold && pose_ && t - pose_time_ <= max_pose_age_s_) {
    fresh = pose_;
    if (compensate_ && last_face_world_ && robot_ && t - face_world_time_ <= 3.0) {
      const auto r = toRobotFrame((*last_face_world_)[0], (*last_face_world_)[1], *robot_);
      if (r[0] > 0.05) {                                   // still in front of the robot
        FacePose c;
        c.x = -r[1];
        c.y = face_y_;
        c.z = r[0];
        fresh = c;
      }
    }
  }
  const auto rec = hold ? std::nullopt : recoveryTarget();
  const double face_z = fresh ? fresh->z : (rec ? std::hypot(rec->fwd, rec->left) : 0.0);
  const bool want_forward = fresh || rec;
  const bool still = !robot_ || stationaryAt(t);           // no base pose: rely on the settle time alone
  if (base_cmd_) {
    const FastCommand fc = fast_.step(fresh, t, want_forward ? forwardOk(t, face_z) : false, rec, still);
    if (!hold && fc.kind == FastCommand::Kind::TURN) sendBaseTurn(fc.value, fc.speed);
    else if (!hold && fc.kind == FastCommand::Kind::MOVE) sendBaseMove(fc.value, fc.speed);
    if (mode_ == VisionMode::FACE) publishState(hold ? "PAUSED" : fc.state);      // HAND / PAUSE: processFrame() owns the state
    return;
  }
  const ServoCommand cmd = servo_.step(fresh, t, want_forward ? forwardOk(t, face_z) : false, rec, still);
  const bool active = cmd.vx != 0.0 || cmd.vth != 0.0;
  if (active || moving_) sendVelocity(cmd.vx, cmd.vth);          // idle publishes nothing: teleop / other commands keep working
  moving_ = active;
  if (mode_ == VisionMode::FACE) publishState(hold ? "PAUSED" : cmd.state);
}

void VisionFaceNode::sendBaseTurn(double deg, double speed)
{
  if (!turn_pub_) return;
  geometry_msgs::msg::Vector3Stamped m;
  m.header.stamp = now();
  m.vector.x = deg;
  m.vector.y = speed;
  turn_pub_->publish(m);
  last_base_cmd_time_ = nowSec();
  RCLCPP_INFO(get_logger(), "base_turn %+.1f deg @ %.2f", deg, speed);
}

void VisionFaceNode::sendBaseMove(double cm, double speed)
{
  if (!move_pub_) return;
  geometry_msgs::msg::Vector3Stamped m;
  m.header.stamp = now();
  m.vector.x = cm;
  m.vector.y = speed;
  move_pub_->publish(m);
  last_base_cmd_time_ = nowSec();
  RCLCPP_INFO(get_logger(), "base_move %+.1f cm @ %.2f", cm, speed);
}

void VisionFaceNode::stopBase()
{
  if (!turn_pub_ || !move_pub_) return;
  if (nowSec() - last_base_cmd_time_ > 5.0) return;       // nothing of ours can still be running: do not touch the base (e.g. a nav goal)
  geometry_msgs::msg::Vector3Stamped m;
  m.header.stamp = now();
  turn_pub_->publish(m);                                  // x = 0 = stop
  move_pub_->publish(m);
  last_base_cmd_time_ = -1e9;
}

void VisionFaceNode::sendVelocity(double vx, double vth)
{
  if (!vel_pub_) return;
  geometry_msgs::msg::Twist t;
  t.linear.x = vx;
  t.angular.z = vth;
  vel_pub_->publish(t);
}

// ── Display, stream, record ────────────────────────────────────────────────────

void VisionFaceNode::updateFps()
{
  ++frames_in_window_;
  const auto n = std::chrono::steady_clock::now();
  const double el = std::chrono::duration<double>(n - fps_window_start_).count();
  if (el >= 1.0) {
    fps_ = static_cast<double>(frames_in_window_) / el;
    fps_window_start_ = n;
    frames_in_window_ = 0;
  }
}

void VisionFaceNode::drawCrosshair(cv::Mat & frame) const
{
  const int cx = std::clamp(frame.cols / 2 + crosshair_offset_x_px_, 0, frame.cols - 1);
  const int cy = std::clamp(frame.rows / 2 + crosshair_offset_y_px_, 0, frame.rows - 1);
  const cv::Scalar green(0, 255, 0);
  cv::line(frame, cv::Point(0, cy), cv::Point(frame.cols, cy), green, 1);
  cv::line(frame, cv::Point(cx, 0), cv::Point(cx, frame.rows), green, 1);
}

void VisionFaceNode::drawFace(cv::Mat & frame, const std::optional<cv::Rect2d> & box, const std::optional<FacePose> & pose) const
{
  if (box && pose) {
    const cv::Rect r(static_cast<int>(box->x), static_cast<int>(box->y), static_cast<int>(box->width), static_cast<int>(box->height));
    cv::rectangle(frame, r, cv::Scalar(0, 255, 0), 2);
    const std::string label = cv::format("face z=%.2fm x=%+.2fm", pose->z, pose->x);
    int base = 0;
    const cv::Size ts = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &base);
    const int top = std::max(r.y, ts.height + 4);
    cv::rectangle(frame, cv::Point(r.x, top - ts.height - 4), cv::Point(r.x + ts.width, top + base - 4), cv::Scalar(0, 255, 0), cv::FILLED);
    cv::putText(frame, label, cv::Point(r.x, top - 6), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 0), 1);
  }
  cv::putText(frame, cv::format("%s  %.0f fps  %s", autonomous_ ? "AUTO" : "POSE", fps_, last_state_.c_str()), cv::Point(8, 20),
    cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 255, 255), 1);
}

void VisionFaceNode::displayFrame(cv::Mat & frame)
{
  if (!show_window_) return;
  try {
    drawCrosshair(frame);
    cv::imshow(window_name_, frame);
    const int key = cv::waitKey(1);
    if (key == 'q' || key == 27) rclcpp::shutdown();
  } catch (const cv::Exception & e) {
    show_window_ = false;
    RCLCPP_ERROR(get_logger(), "display failed, disabled: %s", e.what());
  }
}

// Same pipeline as vision_geo / vision_video (robotX): appsrc ! videoconvert ! x264enc ! rtph264pay ! udpsink.
// The RAISA NUC has no x264enc, so codec "auto" falls back to JPEG RTP (what script/gst_host.sh receives).
bool VisionFaceNode::ensureStreamWriter()
{
  if (!enable_stream_) return false;
  if (stream_writer_initialized_) return stream_writer_.isOpened();
  stream_writer_initialized_ = true;
  // stream_width / stream_height <= 0 = the camera's own size. A different aspect ratio squashes the picture, so keep it 16:9 for the C922.
  if (stream_width_ <= 0 || stream_height_ <= 0) {
    stream_width_ = frame_size_.width;
    stream_height_ = frame_size_.height;
  }
  const double cam_ar = frame_size_.height > 0 ? frame_size_.width / static_cast<double>(frame_size_.height) : 0.0;
  if (cam_ar > 0.0 && std::fabs(cam_ar - stream_width_ / static_cast<double>(stream_height_)) > 0.02) {
    RCLCPP_WARN(get_logger(), "stream %dx%d has a different aspect ratio than the camera %dx%d: the picture will be stretched",
      stream_width_, stream_height_, frame_size_.width, frame_size_.height);
  }

  const auto sink = [&]() {
    std::ostringstream s;
    s << "udpsink host=" << stream_host_ << " port=" << stream_port_ << " sync=false async=false";
    return s.str();
  };
  const auto pipeline = [&](const std::string & codec) {
    std::ostringstream p;
    p << "appsrc is-live=true do-timestamp=true format=time ! "
      << "video/x-raw,format=BGR,width=" << stream_width_ << ",height=" << stream_height_ << ",framerate=" << stream_fps_ << "/1 ! "
      << "videoconvert ! ";
    if (codec == "h264") {
      p << "x264enc tune=zerolatency bitrate=" << stream_bitrate_kbps_ << " speed-preset=superfast key-int-max=" << stream_fps_
        << " byte-stream=true ! rtph264pay config-interval=1 pt=96 ! ";
    } else {
      p << "video/x-raw,format=I420 ! jpegenc quality=" << stream_jpeg_quality_ << " ! rtpjpegpay ! ";   // rtpjpegpay needs 4:2:0
    }
    p << sink();
    return p.str();
  };

  std::vector<std::string> order;
  if (stream_codec_ == "h264" || stream_codec_ == "jpeg") {
    order = {stream_codec_};
  } else {
    // auto: look for the encoder first, so a missing x264enc is one info line and not an OpenCV / GStreamer warning
    if (std::system("gst-inspect-1.0 x264enc >/dev/null 2>&1") == 0) {
      order = {"h264", "jpeg"};
    } else {
      RCLCPP_INFO(get_logger(), "stream: x264enc is not installed, using JPEG RTP (stream_codec: jpeg)");
      order = {"jpeg"};
    }
  }
  for (const auto & codec : order) {
    const std::string pipe = pipeline(codec);
    if (stream_writer_.open(pipe, cv::CAP_GSTREAMER, 0, static_cast<double>(stream_fps_), cv::Size(stream_width_, stream_height_), true)) {
      stream_active_codec_ = codec;
      RCLCPP_INFO(get_logger(), "Streaming %s to udp://%s:%d (%dx%d @ %d fps)", codec.c_str(), stream_host_.c_str(), stream_port_,
        stream_width_, stream_height_, stream_fps_);
      return true;
    }
    RCLCPP_WARN(get_logger(), "stream: pipeline not available (%s): %s", codec.c_str(), pipe.c_str());
  }
  RCLCPP_ERROR(get_logger(), "Failed to open any GStreamer stream pipeline. Disabling stream.");
  enable_stream_ = false;
  return false;
}

void VisionFaceNode::undistortForStream(cv::Mat & img)
{
  if (camera_.K.empty() || camera_.dist.empty() || cv::countNonZero(camera_.dist) == 0) return;
  if (stream_map1_.empty() || stream_map_size_ != img.size()) {
    const cv::Mat k = camera_.matrixFor(img.size());
    const cv::Mat new_k = cv::getOptimalNewCameraMatrix(k, camera_.dist, img.size(), stream_undistort_alpha_, img.size());
    cv::initUndistortRectifyMap(k, camera_.dist, cv::Mat(), new_k, img.size(), CV_16SC2, stream_map1_, stream_map2_);
    stream_map_size_ = img.size();
  }
  cv::Mat out;
  cv::remap(img, out, stream_map1_, stream_map2_, cv::INTER_LINEAR);
  img = out;
}

void VisionFaceNode::streamFrame(const cv::Mat & annotated)
{
  if (!ensureStreamWriter()) return;
  const auto t = std::chrono::steady_clock::now();
  if (t - last_stream_write_ < std::chrono::duration<double>(1.0 / std::max(1, stream_fps_))) return;
  last_stream_write_ = t;
  cv::Mat img = annotated;
  if (stream_undistort_) {
    img = annotated.clone();
    undistortForStream(img);
  }
  cv::Mat out;
  if (img.cols != stream_width_ || img.rows != stream_height_) cv::resize(img, out, cv::Size(stream_width_, stream_height_));
  else out = img;
  drawCrosshair(out);
  stream_writer_.write(out);
}

// Raw recording (no boxes / crosshair): H.264 mp4 through GStreamer when x264enc exists, else Motion-JPEG .avi.
void VisionFaceNode::recordFrame(const cv::Mat & frame)
{
  if (!record_video_ || frame.empty()) return;
  if (!record_writer_.isOpened()) {
    if (record_failed_) return;
    std::error_code ec;
    std::filesystem::create_directories(record_dir_, ec);
    char stamp[32];
    const std::time_t tt = std::time(nullptr);
    std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&tt));
    const auto base = std::filesystem::absolute(record_dir_) / ("vision_face_" + std::string(stamp));
    const double fps = camera_fps_ > 0 ? camera_fps_ : std::max(1.0, process_hz_);
    std::ostringstream p;
    p << "appsrc ! videoconvert ! video/x-raw,format=I420 ! x264enc speed-preset=superfast pass=quant quantizer=18 key-int-max="
      << static_cast<int>(fps) << " ! h264parse ! mp4mux reserved-max-duration=7200000000000 reserved-moov-update-period=1000000000 ! "
      << "filesink location=\"" << base.string() << ".mp4\"";
    std::string path = base.string() + ".mp4";
    if (!record_writer_.open(p.str(), cv::CAP_GSTREAMER, 0, fps, frame.size(), true)) {
      path = base.string() + ".avi";
      if (!record_writer_.open(path, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), fps, frame.size(), true)) {
        RCLCPP_ERROR(get_logger(), "record_video: cannot open %s, recording off", path.c_str());
        record_failed_ = true;
        return;
      }
    }
    RCLCPP_INFO(get_logger(), "record_video: raw frames -> %s (%dx%d @ %.0f fps)", path.c_str(), frame.cols, frame.rows, fps);
  }
  record_writer_.write(frame);
}
