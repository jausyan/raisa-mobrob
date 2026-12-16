#include <gtest/gtest.h>

#include <opencv2/calib3d.hpp>

#include "face_pose_.hpp"

static const std::vector<double> kK = {712.9663024127308, 0.0, 499.3825459463081, 0.0, 713.9625163926592, 250.9558447798939, 0.0, 0.0, 1.0};
static const std::vector<double> kD = {0.036949687792914326, 0.05051629195089432, 0.000900574106448432, 0.00833914564205936, -0.26889381179813177};

// where a real 0.15 x 0.15 m face at camera-frame (x right, y down, z forward) lands in the image, through the real calibration
static cv::Rect2d projectBox(const CameraModel & cam, double x, double y, double z, double w = 0.15, double h = 0.15)
{
  std::vector<cv::Point3d> pts = {{x - w / 2, y - h / 2, z}, {x + w / 2, y - h / 2, z}, {x + w / 2, y + h / 2, z}, {x - w / 2, y + h / 2, z}};
  std::vector<cv::Point2d> px;
  cv::projectPoints(pts, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), cam.K, cam.dist, px);
  double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
  for (auto & p : px) { x0 = std::min(x0, p.x); y0 = std::min(y0, p.y); x1 = std::max(x1, p.x); y1 = std::max(y1, p.y); }
  return cv::Rect2d(x0, y0, x1 - x0, y1 - y0);
}

class Pose : public ::testing::Test
{
protected:
  CameraModel cam = CameraModel::fromParams(kK, kD, cv::Size(960, 540));
};

TEST_F(Pose, RecoversKnownPositions)
{
  const double cases[][3] = {{0, 0, 0.5}, {0.1, -0.05, 0.8}, {-0.2, 0.1, 1.5}, {0.3, 0, 2.5}, {0, 0, 4.0}};
  for (const auto & c : cases) {
    auto p = solveFacePose(projectBox(cam, c[0], c[1], c[2]), cam, cv::Size(960, 540), 0.15, 0.15);
    ASSERT_TRUE(p) << "z=" << c[2];
    EXPECT_NEAR(p->z, c[2], 0.03 * c[2]);
    EXPECT_NEAR(p->x, c[0], 0.03 + 0.02 * c[2]);
    EXPECT_NEAR(p->y, c[1], 0.03 + 0.02 * c[2]);
  }
}

TEST_F(Pose, BearingSignIsRosYaw)
{
  auto left = solveFacePose(projectBox(cam, -0.3, 0, 1.0), cam, cv::Size(960, 540), 0.15, 0.15);     // x < 0 = left of the axis
  auto right = solveFacePose(projectBox(cam, 0.3, 0, 1.0), cam, cv::Size(960, 540), 0.15, 0.15);
  ASSERT_TRUE(left && right);
  EXPECT_GT(left->bearing(), 0);
  EXPECT_LT(right->bearing(), 0);
  EXPECT_NEAR(left->bearing(), std::atan2(0.3, 1.0), 0.03);
  auto above = solveFacePose(projectBox(cam, 0, -0.3, 1.0), cam, cv::Size(960, 540), 0.15, 0.15);
  ASSERT_TRUE(above);
  EXPECT_GT(above->elevation(), 0.1);
}

TEST_F(Pose, RejectsAbsurdDepth)
{
  EXPECT_FALSE(solveFacePose(cv::Rect2d(400, 200, 3, 3), cam, cv::Size(960, 540), 0.15, 0.15));     // tiny box = far beyond 6 m
}

TEST_F(Pose, OtherResolutionScalesTheMatrix)
{
  const cv::Rect2d b = projectBox(cam, 0.1, 0, 1.2);
  auto full = solveFacePose(b, cam, cv::Size(960, 540), 0.15, 0.15);
  auto half = solveFacePose(cv::Rect2d(b.x / 2, b.y / 2, b.width / 2, b.height / 2), cam, cv::Size(480, 270), 0.15, 0.15);
  ASSERT_TRUE(full && half);
  EXPECT_NEAR(half->z, full->z, 0.03 * full->z);
}

TEST_F(Pose, CrosshairShiftIsZeroWithoutOffsetAndSignedWithIt)
{
  EXPECT_EQ(crosshairShift(cam, cv::Size(960, 540), 0, 0, 1.0), cv::Point2d(0, 0));
  const auto s = crosshairShift(cam, cv::Size(960, 540), 100, -50, 2.0);
  EXPECT_GT(s.x, 0);       // crosshair right of centre = positive x shift
  EXPECT_LT(s.y, 0);
  EXPECT_NEAR(s.x, 2.0 * 100 / 713.0, 0.03);
}

TEST(Smoother, FirstPoseIsKeptThenFiltered)
{
  PoseSmoother sm(0.5);
  FacePose a;
  a.z = 1.0;
  EXPECT_DOUBLE_EQ(sm.update(a).z, 1.0);
  FacePose b;
  b.z = 2.0;
  EXPECT_DOUBLE_EQ(sm.update(b).z, 1.5);
  sm.reset();
  EXPECT_DOUBLE_EQ(sm.update(b).z, 2.0);
}
