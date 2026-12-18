#include "face_pose_.hpp"

#include <cmath>

#include <opencv2/calib3d.hpp>

double FacePose::bearing() const { return std::atan2(-x, z); }
double FacePose::elevation() const { return std::atan2(-y, z); }

CameraModel CameraModel::fromParams(const std::vector<double> & matrix, const std::vector<double> & dist_coeffs, cv::Size calib_size)
{
  CameraModel m;
  m.K = cv::Mat::eye(3, 3, CV_64F);
  if (matrix.size() == 9) {
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) m.K.at<double>(r, c) = matrix[static_cast<size_t>(r * 3 + c)];
  }
  m.dist = cv::Mat::zeros(1, 5, CV_64F);
  for (size_t i = 0; i < std::min<size_t>(5, dist_coeffs.size()); ++i) m.dist.at<double>(0, static_cast<int>(i)) = dist_coeffs[i];
  m.calib_size = calib_size;
  return m;
}

cv::Mat CameraModel::matrixFor(cv::Size frame) const
{
  if (calib_size.width <= 0 || calib_size.height <= 0 || frame == calib_size || frame.width <= 0) return K;
  const double sx = frame.width / static_cast<double>(calib_size.width);
  const double sy = frame.height / static_cast<double>(calib_size.height);
  cv::Mat k = K.clone();
  k.at<double>(0, 0) *= sx;
  k.at<double>(0, 2) *= sx;
  k.at<double>(1, 1) *= sy;
  k.at<double>(1, 2) *= sy;
  return k;
}

std::optional<FacePose> solveFacePose(const cv::Rect2d & box, const CameraModel & cam, cv::Size frame,
                                      double face_width_m, double face_height_m)
{
  const double hw = face_width_m / 2.0, hh = face_height_m / 2.0;
  const std::vector<cv::Point3d> obj = {{-hw, -hh, 0.0}, {hw, -hh, 0.0}, {hw, hh, 0.0}, {-hw, hh, 0.0}};      // TL TR BR BL, y down
  const std::vector<cv::Point2d> img = {{box.x, box.y}, {box.x + box.width, box.y}, {box.x + box.width, box.y + box.height},
                                        {box.x, box.y + box.height}};
  cv::Mat rvec, tvec;
  if (!cv::solvePnP(obj, img, cam.matrixFor(frame), cam.dist, rvec, tvec, false, cv::SOLVEPNP_IPPE)) return std::nullopt;
  FacePose p;
  p.x = tvec.at<double>(0);
  p.y = tvec.at<double>(1);
  p.z = tvec.at<double>(2);
  if (!(p.z >= kMinFaceZ && p.z <= kMaxFaceZ)) return std::nullopt;
  return p;
}

cv::Point2d crosshairShift(const CameraModel & cam, cv::Size frame, int dx_px, int dy_px, double z)
{
  if (frame.width <= 0 || (dx_px == 0 && dy_px == 0)) return {0.0, 0.0};
  const cv::Point2f c(frame.width / 2.0f, frame.height / 2.0f);
  const std::vector<cv::Point2f> px = {c, {c.x + static_cast<float>(dx_px), c.y + static_cast<float>(dy_px)}};
  std::vector<cv::Point2f> n;
  cv::undistortPoints(px, n, cam.matrixFor(frame), cam.dist);
  return {(n[1].x - n[0].x) * z, (n[1].y - n[0].y) * z};
}

FacePose PoseSmoother::update(const FacePose & p)
{
  if (!have_) {
    last_ = p;
    have_ = true;
    return p;
  }
  last_.x += alpha_ * (p.x - last_.x);
  last_.y += alpha_ * (p.y - last_.y);
  last_.z += alpha_ * (p.z - last_.z);
  return last_;
}
