#include <gtest/gtest.h>

#include <cmath>

#include "pose_history_.hpp"

TEST(History, InterpolatesPositionAndYawTheShortWay)
{
  PoseHistory h;
  h.push(0.0, 0.0, 0.0, 3.0);
  h.push(1.0, 1.0, 2.0, -3.0);                       // yaw wraps through pi
  const auto m = h.at(0.5);
  ASSERT_TRUE(m);
  EXPECT_NEAR((*m)[0], 0.5, 1e-9);
  EXPECT_NEAR((*m)[1], 1.0, 1e-9);
  EXPECT_NEAR(std::cos((*m)[2]), -1.0, 0.02);        // about pi, not 0
}

TEST(History, OutsideTheSpanIsNotGuessed)
{
  PoseHistory h(1.0);
  EXPECT_FALSE(h.at(0.0));
  h.push(1.0, 0, 0, 0);
  h.push(2.0, 0, 0, 0);
  EXPECT_FALSE(h.at(0.5));                           // older than the first sample
  EXPECT_TRUE(h.at(2.2));                            // a little ahead: newest pose
  EXPECT_FALSE(h.at(3.0));                           // too far ahead
  h.push(3.5, 0, 0, 0);                              // old samples are dropped (keep 1 s)
  EXPECT_FALSE(h.at(1.5));
}

TEST(History, FrameConversionsRoundTrip)
{
  const std::array<double, 3> base = {1.0, 2.0, M_PI / 2};       // at (1,2) facing +y
  const auto r = toRobotFrame(1.0, 5.0, base);                   // a point 3 m ahead
  EXPECT_NEAR(r[0], 3.0, 1e-9);
  EXPECT_NEAR(r[1], 0.0, 1e-9);
  const auto m = toMapFrame(0.0, 1.0, base);                     // 1 m to the left of a robot facing +y = -x side
  EXPECT_NEAR(m[0], 0.0, 1e-9);
  EXPECT_NEAR(m[1], 2.0, 1e-9);
  const auto back = toRobotFrame(m[0], m[1], base);
  EXPECT_NEAR(back[1], 1.0, 1e-9);
}

// the point of it all: a face seen 0.3 s ago while the robot turned on is still found where it really is
TEST(History, StaleFaceIsCorrectedForTheTurnSinceTheFrame)
{
  PoseHistory h;
  for (int i = 0; i <= 10; ++i) h.push(i * 0.1, 0, 0, 0.1 * i * 0.2);       // turning left at 0.2 rad/s
  const double t_frame = 0.5, t_now = 0.8;
  const auto base_then = *h.at(t_frame), base_now = *h.at(t_now);
  const auto face_world = toMapFrame(1.0, 0.1, base_then);                   // measured 1 m ahead, 0.1 m left at the frame time
  const auto rel = toRobotFrame(face_world[0], face_world[1], base_now);
  // since the frame the robot turned 0.06 rad left, so the face is now about 0.06 rad further RIGHT of the nose
  EXPECT_NEAR(std::atan2(rel[1], rel[0]), std::atan2(0.1, 1.0) - 0.06, 0.005);
}
