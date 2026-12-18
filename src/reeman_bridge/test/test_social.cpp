#include <gtest/gtest.h>
#include "social_.hpp"

static std::vector<Vec2> blob(double cx, double cy) {
  std::vector<Vec2> v;
  for (int i = 0; i < 6; ++i) v.push_back({cx + 0.04 * i, cy + 0.02 * (i % 2)});
  return v;
}
TEST(social, blobDetected) {
  auto d = detectBlobs(blob(2, 0), {0, 0}, PersonParams());
  ASSERT_EQ(d.size(), 1u);
  EXPECT_NEAR(d[0].x, 2.1, 0.1);
}
TEST(social, wallIsNotABlob) {
  std::vector<Vec2> wall;
  for (int i = 0; i < 100; ++i) wall.push_back({2.0, i * 0.05 - 2.5});
  EXPECT_TRUE(detectBlobs(wall, {0, 0}, PersonParams()).empty());
}
TEST(social, onlyMovingBlobsArePeople) {
  PeopleTracker tr;
  for (int k = 0; k < 20; ++k) tr.update({{3.0, 1.0}, {1.0 + 0.1 * k, 0.0}}, 0.1 * k);
  auto p = tr.people(2.0);
  ASSERT_EQ(p.size(), 1u);
  EXPECT_GT(p[0].pos.x, 2.0);
}
TEST(social, speedRamp) {
  SocialParams p;
  EXPECT_DOUBLE_EQ(speedForDistance(0.5, p), p.v_min);
  EXPECT_DOUBLE_EQ(speedForDistance(9.0, p), p.v_max);
  EXPECT_GT(speedForDistance(1.7, p), p.v_min);
}
TEST(social, holdThenResume) {
  SocialPolicy pol;
  EXPECT_EQ(pol.step(5.0, true, true, 0.0).state, SocialState::CLEAR);
  EXPECT_EQ(pol.step(2.0, true, true, 1.0).state, SocialState::SLOW);
  auto a = pol.step(0.8, true, true, 2.0);
  EXPECT_TRUE(a.cancel_goal);
  EXPECT_EQ(a.state, SocialState::HOLD);
  EXPECT_FALSE(pol.step(5.0, false, true, 2.5).resume_goal);   // clear, but not long enough
  EXPECT_TRUE(pol.step(5.0, false, true, 4.5).resume_goal);
  EXPECT_EQ(pol.state(), SocialState::CLEAR);
}
TEST(social, noHoldWithoutGoal) {
  SocialPolicy pol;
  EXPECT_FALSE(pol.step(0.5, false, false, 0.0).cancel_goal);
}
