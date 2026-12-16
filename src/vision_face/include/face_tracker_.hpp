#ifndef FACE_TRACKER__HPP
#define FACE_TRACKER__HPP

#include <optional>
#include <vector>

#include <opencv2/core.hpp>

struct TrackerParams
{
  double gate = 1.0;        // a detection belongs to the lock if its centre is within gate * lock width
  double min_scale = 0.5;   // ... and its width is within [min_scale, max_scale] * lock width
  double max_scale = 2.0;
  double ema = 0.6;         // box smoothing, 1 = none
  double hold_s = 0.8;      // after the face vanishes the lock is kept this long (a short occlusion must not hand it over)
};

/// Single-target tracker: locks the largest face and follows it, so a second person cannot steal the lock.
class FaceTracker
{
public:
  explicit FaceTracker(const TrackerParams & p = TrackerParams()) : p_(p) {}

  bool locked() const { return locked_.has_value(); }
  void reset() { locked_.reset(); }

  /// The smoothed target box if it was seen in this frame, else nullopt. t in seconds.
  std::optional<cv::Rect2d> update(const std::vector<cv::Rect2d> & boxes, double t);

private:
  std::optional<cv::Rect2d> lockLargest(const std::vector<cv::Rect2d> & boxes, double t);

  TrackerParams p_;
  std::optional<cv::Rect2d> locked_;
  double last_seen_ = 0.0;
};

#endif  // FACE_TRACKER__HPP
