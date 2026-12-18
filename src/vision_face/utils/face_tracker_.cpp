#include "face_tracker_.hpp"

#include <cmath>

std::optional<cv::Rect2d> FaceTracker::lockLargest(const std::vector<cv::Rect2d> & boxes, double t)
{
  if (boxes.empty()) return std::nullopt;
  const cv::Rect2d * best = &boxes[0];
  for (const auto & b : boxes) {
    if (b.area() > best->area()) best = &b;
  }
  locked_ = *best;
  last_seen_ = t;
  return locked_;
}

std::optional<cv::Rect2d> FaceTracker::update(const std::vector<cv::Rect2d> & boxes, double t)
{
  if (!locked_) return lockLargest(boxes, t);

  const cv::Rect2d lk = *locked_;
  const cv::Point2d lc(lk.x + lk.width / 2.0, lk.y + lk.height / 2.0);
  const cv::Rect2d * best = nullptr;
  double best_d = 1e18;
  for (const auto & b : boxes) {
    const double d = std::hypot(b.x + b.width / 2.0 - lc.x, b.y + b.height / 2.0 - lc.y);
    const double ratio = b.width / std::max(lk.width, 1e-6);
    if (d <= p_.gate * lk.width && ratio >= p_.min_scale && ratio <= p_.max_scale && d < best_d) {
      best = &b;
      best_d = d;
    }
  }
  if (best != nullptr) {
    const double a = p_.ema;
    locked_ = cv::Rect2d(a * best->x + (1 - a) * lk.x, a * best->y + (1 - a) * lk.y,
                         a * best->width + (1 - a) * lk.width, a * best->height + (1 - a) * lk.height);
    last_seen_ = t;
    return locked_;
  }
  if (t - last_seen_ > p_.hold_s) {    // really gone: free the lock
    locked_.reset();
    return lockLargest(boxes, t);
  }
  return std::nullopt;
}
