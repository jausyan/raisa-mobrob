#include "fast_servo_.hpp"

#include <algorithm>
#include <cmath>

namespace
{
constexpr double kDeg = M_PI / 180.0;
}  // namespace

double interpolate(const std::vector<std::pair<double, double>> & t, double x)
{
  if (t.empty()) return 0.0;
  if (t.size() == 1) return t[0].second;
  size_t i = 1;
  while (i + 1 < t.size() && x > t[i].first) ++i;
  const auto & a = t[i - 1];
  const auto & b = t[i];
  return a.second + (b.second - a.second) * (x - a.first) / (b.first - a.first);
}

void FastServo::reset()
{
  last_seen_.reset();
  ready_at_ = -1e9;
  last_label_ = "SETTLE";
}

FastCommand FastServo::step(const std::optional<FacePose> & pose, double t, bool forward_ok,
                            const std::optional<RecoveryTarget> & recovery, bool stationary)
{
  FastCommand c;
  if (pose) last_seen_ = t;
  if (t < ready_at_) {                                  // the last command is still being executed by the base
    c.state = last_label_;
    return c;
  }

  std::optional<double> bearing, dist;
  std::string state = "SEARCH";
  if (pose) {
    bearing = pose->bearing();
    dist = pose->z;
  } else if (last_seen_ && t - *last_seen_ <= p_.lost_timeout) {
    c.state = "HOLD";                                   // short loss: do nothing, never move blind
    return c;
  } else if (last_seen_ && p_.recovery && recovery && t - *last_seen_ <= p_.recovery_timeout) {
    bearing = std::atan2(recovery->left, recovery->fwd);
    dist = std::hypot(recovery->fwd, recovery->left);
    state = "RECOVER";
  } else {
    c.state = last_seen_ ? "LOST" : "SEARCH";
    return c;
  }
  const auto label = [&](const char * name) { return state == "RECOVER" ? std::string("RECOVER") : std::string(name); };
  if (!stationary) {                                    // still rolling out of the last motion: measure only when it is still
    c.state = label("SETTLE");
    return c;
  }

  const double b = *bearing, err = *dist - p_.face_dist;
  const double a_deg = std::fabs(b) / kDeg;
  if (a_deg > p_.deadband_deg) {
    double speed = a_deg > p_.fast_turn_above_deg ? p_.turn_fast : p_.turn_slow;
    double cmd = a_deg - interpolate(p_.turn_overshoot_deg, speed);
    if (cmd < p_.min_turn_cmd_deg && speed != p_.turn_slow) {          // fast would overshoot past the face: go slow
      speed = p_.turn_slow;
      cmd = a_deg - interpolate(p_.turn_overshoot_deg, speed);
    }
    cmd = std::min(std::max(cmd, p_.min_turn_cmd_deg), p_.max_turn_cmd_deg);
    c.kind = FastCommand::Kind::TURN;
    c.value = b > 0 ? cmd : -cmd;
    c.speed = speed;
    c.state = label("ALIGN");
    ready_at_ = t + p_.busy_min_s;
    last_label_ = c.state;
    return c;
  }
  if (err > p_.dist_tol && p_.fwd_enabled && a_deg < p_.drive_cone_deg) {
    if (!forward_ok) {
      c.state = "BLOCKED";
      return c;
    }
    double speed = err > p_.fast_move_above_m ? p_.move_fast : p_.move_slow;
    double cmd = err * 100.0 - interpolate(p_.move_overshoot_cm, speed);
    if (cmd < p_.min_move_cmd_cm && speed != p_.move_slow) {
      speed = p_.move_slow;
      cmd = err * 100.0 - interpolate(p_.move_overshoot_cm, speed);
    }
    cmd = std::min(std::max(cmd, p_.min_move_cmd_cm), p_.max_move_cmd_cm);
    c.kind = FastCommand::Kind::MOVE;
    c.value = cmd;
    c.speed = speed;
    c.state = label("APPROACH");
    ready_at_ = t + p_.busy_min_s;
    last_label_ = c.state;
    return c;
  }
  c.state = state == "RECOVER" ? "RECOVER" : "ON_TARGET";
  return c;
}
