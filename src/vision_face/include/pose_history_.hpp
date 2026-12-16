#ifndef POSE_HISTORY__HPP
#define POSE_HISTORY__HPP

#include <array>
#include <deque>
#include <optional>

/// Short history of the base pose (x, y, yaw in the map frame) with interpolation by time.
/// It is what makes the servo delay-proof: a face measured 0.3 s ago is anchored to the base pose AT THAT TIME, so the
/// controller knows how far the robot has turned / moved since and does not keep turning on stale data.
class PoseHistory
{
public:
  explicit PoseHistory(double keep_s = 3.0) : keep_s_(keep_s) {}

  void push(double t, double x, double y, double yaw);
  /// Interpolated {x, y, yaw} at time t, nullopt if t is outside the recorded span (more than max_extrap beyond the newest).
  std::optional<std::array<double, 3>> at(double t, double max_extrap = 0.3) const;
  bool empty() const { return h_.empty(); }
  void clear() { h_.clear(); }

private:
  struct Sample { double t, x, y, yaw; };
  std::deque<Sample> h_;
  double keep_s_;
};

/// A point (px, py) in the map frame, seen from the base pose {x, y, yaw}: fwd = ahead, left = to the left.
std::array<double, 2> toRobotFrame(double px, double py, const std::array<double, 3> & base);
/// A point given in the robot frame (fwd, left) as seen from the base pose, in the map frame.
std::array<double, 2> toMapFrame(double fwd, double left, const std::array<double, 3> & base);

#endif  // POSE_HISTORY__HPP
