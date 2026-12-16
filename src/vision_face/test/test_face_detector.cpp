#include <gtest/gtest.h>

#include <opencv2/imgproc.hpp>

#include "face_detector_.hpp"

TEST(Detector, CascadeIsFoundAndLoads)
{
  EXPECT_FALSE(findCascade("haarcascade_frontalface_default.xml").empty());
  EXPECT_NO_THROW(FaceDetector());
}

TEST(Detector, UnknownCascadeThrows)
{
  DetectorParams p;
  p.cascade = "does_not_exist.xml";
  EXPECT_THROW(FaceDetector d(p), std::runtime_error);
}

TEST(Detector, BlankAndNoiseImagesHaveNoFaces)
{
  FaceDetector d;
  EXPECT_TRUE(d.detect(cv::Mat(540, 960, CV_8UC3, cv::Scalar(128, 128, 128))).empty());
  cv::Mat noise(540, 960, CV_8UC3);
  cv::RNG rng(0);
  rng.fill(noise, cv::RNG::UNIFORM, 0, 255);
  EXPECT_LE(d.detect(noise).size(), 1u);
}

TEST(Detector, EmptyImageIsHandled)
{
  FaceDetector d;
  EXPECT_TRUE(d.detect(cv::Mat()).empty());
}
