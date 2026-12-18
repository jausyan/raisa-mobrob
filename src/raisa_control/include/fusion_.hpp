#ifndef FUSION__HPP
#define FUSION__HPP

#include <vector>
#include "math_.hpp"

// Lidar side of the camera/lidar fusion. Points are in the same frame as the robot pose (the Reeman map frame),
// `yaw` is the robot heading, bearings are relative to the heading (+ = left).

// range (m) of the nearest lidar point within +-tol of `bearing`; -1 when there is none between min_r and max_r
double rangeAtBearing(const std::vector<Vec2>& pts, const Vec2& robot, const double yaw, const double bearing,
                      const double tol, const double min_r = 0.3, const double max_r = 5.0);

// distance to the nearest lidar point inside a cone of +-half_angle ahead (max_r when the cone is empty)
double freeAhead(const std::vector<Vec2>& pts, const Vec2& robot, const double yaw, const double half_angle,
                 const double max_r = 5.0);

// Pick the range to a face from the two sensors. The lidar is accurate but only tells "something is at this bearing"
// (it can be the wall behind the person), the face size is rough but is about the face itself. The lidar range is
// used only when it agrees with the face-size range within max(abs_tol, rel_tol * face_range); otherwise the
// face-size range wins. Either may be <= 0 (= not available); returns <= 0 if neither is.
double fuseRange(const double lidar, const double face, const double rel_tol = 0.4, const double abs_tol = 0.5);

#endif
