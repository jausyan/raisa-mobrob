#ifndef FACE_DETECTOR__HPP
#define FACE_DETECTOR__HPP

#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/objdetect.hpp>

struct DetectorParams
{
  std::string cascade = "haarcascade_frontalface_default.xml";   // file name (searched) or a full path
  double scale_factor = 1.1;
  int min_neighbors = 5;      // higher = fewer false faces, more misses
  int min_size_px = 40;       // smallest face, full-resolution pixels
  int detect_width = 480;     // the image is shrunk to this width before detection (speed)
};

/// Full path of a Haar cascade: an existing path as is, else the OpenCV data directories. Empty if not found.
std::string findCascade(const std::string & name);

/// Haar-cascade frontal face detector. Throws std::runtime_error if the cascade cannot be loaded.
class FaceDetector
{
public:
  explicit FaceDetector(const DetectorParams & p = DetectorParams());
  std::vector<cv::Rect2d> detect(const cv::Mat & bgr);
  const std::string & cascadePath() const { return path_; }

private:
  DetectorParams p_;
  std::string path_;
  cv::CascadeClassifier cascade_;
};

#endif  // FACE_DETECTOR__HPP
