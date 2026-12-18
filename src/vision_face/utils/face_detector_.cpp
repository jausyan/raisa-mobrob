#include "face_detector_.hpp"

#include <algorithm>
#include <filesystem>
#include <stdexcept>

#include <opencv2/imgproc.hpp>

std::string findCascade(const std::string & name)
{
  namespace fs = std::filesystem;
  if (fs::is_regular_file(name)) return name;
  for (const char * dir : {"/usr/share/opencv4/haarcascades", "/usr/share/opencv/haarcascades",
                           "/usr/local/share/opencv4/haarcascades", "/opt/ros/humble/share/opencv4/haarcascades"}) {
    const fs::path p = fs::path(dir) / name;
    if (fs::is_regular_file(p)) return p.string();
  }
  return "";
}

FaceDetector::FaceDetector(const DetectorParams & p) : p_(p)
{
  path_ = findCascade(p_.cascade);
  if (path_.empty()) throw std::runtime_error("Haar cascade not found: " + p_.cascade);
  if (!cascade_.load(path_)) throw std::runtime_error("cannot load Haar cascade: " + path_);
}

std::vector<cv::Rect2d> FaceDetector::detect(const cv::Mat & bgr)
{
  std::vector<cv::Rect2d> out;
  if (bgr.empty()) return out;
  const double scale = std::min(1.0, p_.detect_width / static_cast<double>(bgr.cols));
  cv::Mat small, gray;
  if (scale < 1.0) cv::resize(bgr, small, cv::Size(), scale, scale, cv::INTER_AREA); else small = bgr;
  cv::cvtColor(small, gray, cv::COLOR_BGR2GRAY);
  cv::equalizeHist(gray, gray);
  const int ms = std::max(8, static_cast<int>(std::lround(p_.min_size_px * scale)));
  std::vector<cv::Rect> found;
  cascade_.detectMultiScale(gray, found, p_.scale_factor, p_.min_neighbors, 0, cv::Size(ms, ms));
  for (const auto & r : found) out.emplace_back(r.x / scale, r.y / scale, r.width / scale, r.height / scale);
  return out;
}
