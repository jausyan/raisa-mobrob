#ifndef FACE_POSE__HPP
#define FACE_POSE__HPP

#include <optional>
#include <vector>

#include <opencv2/core.hpp>

/// Face position in the camera optical frame: x right, y down, z forward (metres).
struct FacePose
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double bearing() const;      // rad, + = face to the robot's LEFT (the sign of a ROS yaw)
  double elevation() const;    // rad, + = face above the optical axis
};

struct CameraModel
{
  cv::Mat K;                   // 3x3 CV_64F, for calib_size
  cv::Mat dist;                // 1x5 CV_64F
  cv::Size calib_size;         // resolution of the calibration (0 = frames always match)

  static CameraModel fromParams(const std::vector<double> & matrix, const std::vector<double> & dist, cv::Size calib_size);
  /// K scaled to another resolution of the same field of view.
  cv::Mat matrixFor(cv::Size frame) const;
};

/// Low-pass filter on the face position: Haar boxes jitter by a few pixels, which becomes jerky motion without it.
class PoseSmoother
{
public:
  explicit PoseSmoother(double alpha = 0.5) : alpha_(alpha) {}
  FacePose update(const FacePose & p);      // alpha = weight of the new pose, 1 = no smoothing
  void reset() { have_ = false; }

private:
  double alpha_;
  bool have_ = false;
  FacePose last_;
};

constexpr double kMinFaceZ = 0.10;
constexpr double kMaxFaceZ = 6.0;

/// cv::solvePnP on the four corners of a Haar box against a width x height face rectangle (z = 0), with the calibrated camera.
/// A Haar box has no landmarks, so no face orientation is observable. nullopt if the depth is not in [kMinFaceZ, kMaxFaceZ].
std::optional<FacePose> solveFacePose(const cv::Rect2d & box, const CameraModel & cam, cv::Size frame,
                                      double face_width_m, double face_height_m);

/// Shift (metres at depth z) of a crosshair offset by (dx, dy) pixels from the image centre; the pose is measured from the crosshair.
cv::Point2d crosshairShift(const CameraModel & cam, cv::Size frame, int dx_px, int dy_px, double z);

#endif  // FACE_POSE__HPP
