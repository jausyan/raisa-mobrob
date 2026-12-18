#ifndef FACE_SERVO__HPP
#define FACE_SERVO__HPP

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "face_pose_.hpp"

/// Visual servoing on the face pose, built for how the Reeman base really behaves (measured on the robot, 2026-12-16):
///   * it IGNORES the size of a turn command: 0.03, 0.1 and 0.2 rad/s all gave the same fixed-rate turn (~1 rad/s while moving)
///   * it starts moving ~0.5 s after the command and needs ~0.3 s to stop after the zero command
///   * a 0.1 s pulse does nothing; 0.2 s turned 9 deg, 0.3 s 11 deg, 0.5 s 17 deg (about 0.063 rad + 0.475 rad/s * pulse)
/// A proportional controller on such a base wobbles forever, so this one works like a stepper: measure the face, send ONE timed
/// pulse (slightly short of the error), wait until the base has stopped and the delay is over, measure again.
///   X (lateral)  -> turn pulses until |bearing| < deadband
///   Z (distance) -> forward pulses (calibrated, see fwd_*), once aligned
///   Y (vertical) -> only measured and published, nothing on this robot can act on it
struct ServoParams
{
  double face_dist = 0.5;         // m, distance to keep from the face
  double dist_tol = 0.06;         // m, no forward motion inside face_dist + dist_tol
  double deadband_deg = 6.0;      // aligned when |bearing| is below this (the base cannot turn less than ~9 deg)
  // turn pulse model (calibrated): rotation = turn_offset + turn_rate * pulse
  double turn_cmd = 0.10;         // rad/s sent during a pulse (the base ignores the magnitude, sign = direction)
  double turn_offset = 0.063;     // rad
  double turn_rate = 0.475;       // rad/s
  double turn_gain = 0.8;         // aim at this fraction of the error: stopping short never overshoots into a reversal
  double turn_min_pulse = 0.2;    // s, shorter pulses do nothing
  double turn_max_pulse = 0.6;    // s
  // forward pulse model (calibrated at vx = 0.08): distance = fwd_offset + fwd_rate * pulse. The base moves at ~0.63 m/s once it has
  // started, whatever small vx is sent, and starts ~0.5 s late like the turn. A reverse pulse moved the same distance backwards.
  bool fwd_enabled = true;
  bool fwd_raw = true;            // true: plain proportional speed for the distance (vx = kp * error, continuous, like the first version);
                                  // false: timed forward pulses (step-and-settle, the fwd_* model below)
  double kp_dist = 0.30;          // 1/s   raw mode
  double max_vx = 0.08;           // m/s   raw mode
  double max_accel_vx = 0.10;     // m/s^2 raw mode: smooth start / stop
  double fwd_cmd = 0.08;          // m/s sent during a forward pulse
  double fwd_offset = -0.112;     // m
  double fwd_rate = 0.63;         // m/s effective
  double fwd_gain = 0.8;          // aim at this fraction of the remaining distance
  double fwd_min_pulse = 0.25;    // s (0.2 s only moved 1.4 cm)
  double fwd_max_pulse = 0.45;    // s (~17 cm per step)
  double drive_cone_deg = 8.0;    // forward only while |bearing| is below this
  double settle_s = 1.0;          // after a pulse: base delay (~0.5 s) + stopping (~0.3 s) + margin, before the next decision
  double lost_timeout = 0.5;      // s without the face: stop deciding, then recovery
  // recovery: face lost for good -> turn toward where it was last seen (and approach if fwd_enabled), then give up
  bool recovery = true;
  double recovery_timeout = 10.0; // s after the face was last seen
};

/// Where the last-seen face is now, in the robot frame (fwd = ahead, left = to the robot's left), metres.
struct RecoveryTarget
{
  double fwd = 0.0;
  double left = 0.0;
};

struct ServoCommand
{
  double vx = 0.0;
  double vth = 0.0;
  std::string state = "SEARCH";   // SEARCH ALIGN APPROACH ON_TARGET BLOCKED SETTLE HOLD RECOVER LOST
};

class FaceServo
{
public:
  explicit FaceServo(const ServoParams & p = ServoParams()) : p_(p) {}
  void reset();
  /// pose: the freshest face geometry, nullopt if the face is not visible. t in seconds. forward_ok: the lidar guard's verdict.
  /// recovery: the last-seen face in the robot frame (used only after the face was lost for good).
  /// stationary: the base is not turning / moving (from the base yaw): decisions are only taken while it is.
  ServoCommand step(const std::optional<FacePose> & pose, double t, bool forward_ok = true,
                    const std::optional<RecoveryTarget> & recovery = std::nullopt, bool stationary = true);

  double turnPulse(double angle_rad) const;       // seconds for a turn of this size (clamped)
  double forwardPulse(double dist_m) const;

private:
  ServoParams p_;
  std::optional<double> last_seen_;
  std::optional<double> last_t_;
  double vx_ = 0.0;                               // raw-mode forward speed (ramped)
  std::optional<double> pulse_until_;
  double pulse_end_ = -1e9;
  double pulse_vx_ = 0.0, pulse_vth_ = 0.0;
  std::string pulse_state_;
};

/// Lidar guard. Distance to the nearest point inside +-half_angle ahead of the robot (max_r if the cone is empty).
/// Points and robot pose are in the same frame; min_r skips the robot body.
double nearestInCone(const std::vector<std::pair<float, float>> & points, double rx, double ry, double yaw,
                     double half_angle, double max_r = 5.0, double min_r = 0.15);

/// May the robot drive forward towards a face face_z metres away? obstacle: nearest lidar return ahead, nullopt = no usable
/// lidar data (fail safe: no). The person is themself a lidar return at about face_z, so only things clearly nearer count.
bool forwardAllowed(const std::optional<double> & obstacle, double face_z, double hard_stop = 0.5, double between_margin = 0.35);

#endif  // FACE_SERVO__HPP
