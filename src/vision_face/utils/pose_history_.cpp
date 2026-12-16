#include "pose_history_.hpp"

#include <cmath>

void PoseHistory::push(double t, double x, double y, double yaw)
{
  if (!h_.empty() && t <= h_.back().t) return;       // out of order / duplicate stamp
  h_.push_back({t, x, y, yaw});
  while (!h_.empty() && t - h_.front().t > keep_s_) h_.pop_front();
}

std::optional<std::array<double, 3>> PoseHistory::at(double t, double max_extrap) const
{
  if (h_.empty() || t < h_.front().t - 1e-9 || t > h_.back().t + max_extrap) return std::nullopt;
  if (t >= h_.back().t) return std::array<double, 3>{h_.back().x, h_.back().y, h_.back().yaw};
  size_t i = 1;
  while (i < h_.size() && h_[i].t < t) ++i;
  const Sample & a = h_[i - 1], & b = h_[i];
  const double k = (t - a.t) / std::max(b.t - a.t, 1e-9);
  const double dyaw = std::atan2(std::sin(b.yaw - a.yaw), std::cos(b.yaw - a.yaw));     // shortest way round
  return std::array<double, 3>{a.x + k * (b.x - a.x), a.y + k * (b.y - a.y), a.yaw + k * dyaw};
}

std::array<double, 2> toRobotFrame(double px, double py, const std::array<double, 3> & b)
{
  const double dx = px - b[0], dy = py - b[1], c = std::cos(b[2]), s = std::sin(b[2]);
  return {dx * c + dy * s, -dx * s + dy * c};
}

std::array<double, 2> toMapFrame(double fwd, double left, const std::array<double, 3> & b)
{
  const double c = std::cos(b[2]), s = std::sin(b[2]);
  return {b[0] + fwd * c - left * s, b[1] + fwd * s + left * c};
}
