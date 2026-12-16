#include <gtest/gtest.h>

#include "face_tracker_.hpp"

static cv::Rect2d box(double cx, double cy, double w) { return cv::Rect2d(cx - w / 2, cy - w / 2, w, w); }
static double cx(const cv::Rect2d & b) { return b.x + b.width / 2; }

TEST(Tracker, LocksLargestAndIgnoresBiggerNewcomerFarAway)
{
  FaceTracker t;
  auto a = t.update({box(300, 250, 80), box(700, 250, 60)}, 0.0);
  ASSERT_TRUE(a);
  EXPECT_NEAR(cx(*a), 300, 1);
  auto b = t.update({box(305, 252, 82), box(700, 250, 160)}, 0.1);
  ASSERT_TRUE(b);
  EXPECT_NEAR(cx(*b), 305, 10);
}

TEST(Tracker, ShortOcclusionKeepsLockLongOneFreesIt)
{
  FaceTracker t;
  t.update({box(300, 250, 80)}, 0.0);
  EXPECT_FALSE(t.update({}, 0.3));
  EXPECT_TRUE(t.locked());
  EXPECT_FALSE(t.update({box(700, 250, 90)}, 0.5));      // someone else within hold_s: not taken over
  auto taken = t.update({box(700, 250, 90)}, 1.2);
  ASSERT_TRUE(taken);
  EXPECT_NEAR(cx(*taken), 700, 1);
}

TEST(Tracker, SmoothingFollows)
{
  TrackerParams p;
  p.ema = 0.5;
  FaceTracker t(p);
  t.update({box(300, 250, 80)}, 0.0);
  auto o = t.update({box(340, 250, 80)}, 0.1);
  ASSERT_TRUE(o);
  EXPECT_GT(cx(*o), 300);
  EXPECT_LT(cx(*o), 340);
}

TEST(Tracker, NoBoxesNoLock)
{
  FaceTracker t;
  EXPECT_FALSE(t.update({}, 0.0));
  EXPECT_FALSE(t.locked());
}
