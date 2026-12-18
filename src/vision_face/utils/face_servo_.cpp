#include "face_servo_.hpp"

#include <algorithm>
#include <cmath>

namespace
{
constexpr double kDeg = M_PI / 180.0;
}  // namespace

void FaceServo::reset()
{
  last_seen_.reset();
  last_t_.reset();
  vx_ = 0.0;
  pulse_until_.reset();
  pulse_end_ = -1e9;
  pulse_vx_ = pulse_vth_ = 0.0;
}

double FaceServo::turnPulse(double angle) const
{
  const double d = (p_.turn_gain * std::fabs(angle) - p_.turn_offset) / p_.turn_rate;
  return std::min(std::max(d, p_.turn_min_pulse), p_.turn_max_pulse);
}

double FaceServo::forwardPulse(double dist) const
{
  const double d = (p_.fwd_gain * dist - p_.fwd_offset) / p_.fwd_rate;
  return std::min(std::max(d, p_.fwd_min_pulse), p_.fwd_max_pulse);
}

ServoCommand FaceServo::step(const std::optional<FacePose> & pose, double t, bool forward_ok,
                             const std::optional<RecoveryTarget> & recovery, bool stationary)
{
  const double dt = last_t_ ? std::min(std::max(t - *last_t_, 0.0), 0.2) : 0.05;
  last_t_ = t;
  ServoCommand c;
  // a planned pulse always runs to its end, whatever the camera sees meanwhile
  if (pulse_until_) {
    if (t < *pulse_until_) {
      c.vx = pulse_vx_;
      c.vth = pulse_vth_;
      c.state = pulse_state_;
      if (pose) last_seen_ = t;
      return c;
    }
    pulse_until_.reset();
    pulse_end_ = t;
  }
  // raw forward speed ramp (the speed is only ever non-zero in raw mode); every return below goes through it
  double tvx = 0.0;
  const auto out = [&](const std::string & state, double vth = 0.0) {
    // smooth on the way up; a stop is immediate (the base already reacts ~0.5 s late, a ramp-down would only add to the overshoot)
    if (tvx < vx_) vx_ = tvx; else vx_ += std::min(tvx - vx_, p_.max_accel_vx * dt);
    c.vx = vx_;
    c.vth = vth;
    c.state = state;
    return c;
  };

  // what to steer to: the visible face, or (face lost for good) the last-seen spot
  std::optional<double> bearing, dist;
  std::string state = "SEARCH";
  if (pose) {
    last_seen_ = t;
    bearing = pose->bearing();
    dist = pose->z;
  } else if (last_seen_ && t - *last_seen_ <= p_.lost_timeout) {
    return out("HOLD");                                // short loss: do nothing, never drive blind (the speed ramps to 0)
  } else if (last_seen_ && p_.recovery && recovery && t - *last_seen_ <= p_.recovery_timeout) {
    bearing = std::atan2(recovery->left, recovery->fwd);
    dist = std::hypot(recovery->fwd, recovery->left);
    state = "RECOVER";
  } else if (last_seen_) {
    return out("LOST");
  } else {
    return out("SEARCH");
  }

  const double b = *bearing, err = *dist - p_.face_dist;
  const bool settled = t - pulse_end_ >= p_.settle_s;             // the last pulse has shown its effect
  const auto label = [&](const char * name) { return state == "RECOVER" ? std::string("RECOVER") : std::string(name); };

  if (std::fabs(b) > p_.deadband_deg * kDeg) {                    // not aligned: stop driving, then one turn pulse
    if (std::fabs(vx_) > 1e-3) return out(label("ALIGN"));        // braking first
    if (!stationary || !settled) return out(label("SETTLE"));
    pulse_until_ = t + turnPulse(b);
    pulse_vth_ = b > 0 ? p_.turn_cmd : -p_.turn_cmd;
    pulse_vx_ = 0.0;
    pulse_state_ = label("ALIGN");
    return out(pulse_state_, pulse_vth_);
  }
  if (err > p_.dist_tol && p_.fwd_enabled && std::fabs(b) < p_.drive_cone_deg * kDeg) {
    if (!forward_ok) return out("BLOCKED");
    if (p_.fwd_raw) {                                             // plain proportional speed, continuous
      if (!settled) return out(label("SETTLE"));
      tvx = std::min(p_.kp_dist * err, p_.max_vx);
      return out(label("APPROACH"));
    }
    if (!stationary || !settled) return out(label("SETTLE"));     // pulse mode: step-and-settle
    pulse_until_ = t + forwardPulse(err);
    pulse_vx_ = p_.fwd_cmd;
    pulse_vth_ = 0.0;
    pulse_state_ = label("APPROACH");
    out(pulse_state_);
    c.vx = pulse_vx_;                                             // a pulse is sent as it is, not ramped
    return c;
  }
  return out(state == "RECOVER" ? "RECOVER" : "ON_TARGET");
}

double nearestInCone(const std::vector<std::pair<float, float>> & points, double rx, double ry, double yaw,
                     double half_angle, double max_r, double min_r)
{
  double best = max_r;
  for (const auto & p : points) {
    const double dx = p.first - rx, dy = p.second - ry;
    const double r = std::hypot(dx, dy);
    if (r < min_r || r >= best) continue;
    const double b = std::atan2(std::sin(std::atan2(dy, dx) - yaw), std::cos(std::atan2(dy, dx) - yaw));
    if (std::fabs(b) <= half_angle) best = r;
  }
  return best;
}

bool forwardAllowed(const std::optional<double> & obstacle, double face_z, double hard_stop, double between_margin)
{
  if (!obstacle) return false;
  if (*obstacle < hard_stop) return false;
  return *obstacle >= face_z - between_margin;
}
