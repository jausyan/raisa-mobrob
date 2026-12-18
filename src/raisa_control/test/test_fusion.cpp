#include <gtest/gtest.h>
#include "fusion_.hpp"

TEST(fusion, rangeAtBearingFindsNearestInWindow) {
  Vec2 robot{1.0, 1.0};
  double yaw = M_PI / 2;                                        // facing +y
  std::vector<Vec2> pts = {{1.0, 3.0}, {1.0, 4.0}, {3.0, 1.0}}; // 2 m and 3 m ahead, 2 m to the right (-90 deg)
  EXPECT_NEAR(rangeAtBearing(pts, robot, yaw, 0.0, 0.1), 2.0, 1e-9);
  EXPECT_NEAR(rangeAtBearing(pts, robot, yaw, -M_PI / 2, 0.1), 2.0, 1e-9);
  EXPECT_LT(rangeAtBearing(pts, robot, yaw, M_PI / 2, 0.1), 0.0);   // nothing to the left
  EXPECT_LT(rangeAtBearing(pts, robot, yaw, 0.0, 0.1, 2.5, 5.0), 3.1);
}
TEST(fusion, freeAheadConeAndBody) {
  Vec2 robot{0, 0};
  std::vector<Vec2> pts = {{0.05, 0.0}, {1.5, 0.0}, {0.0, 0.4}};   // body noise, 1.5 m ahead, 0.4 m to the left
  EXPECT_NEAR(freeAhead(pts, robot, 0.0, 20 * DEG2RAD), 1.5, 1e-9);
  EXPECT_NEAR(freeAhead(pts, robot, 0.0, 100 * DEG2RAD), 0.4, 1e-9);
  EXPECT_DOUBLE_EQ(freeAhead({}, robot, 0.0, 0.3, 5.0), 5.0);
}

TEST(fusion, fuseRangeRejectsDisagreeingLidar) {
  EXPECT_DOUBLE_EQ(fuseRange(1.5, 1.4), 1.5);        // agree: lidar (accurate)
  EXPECT_DOUBLE_EQ(fuseRange(4.5, 1.4), 1.4);        // lidar sees the wall behind: face size wins
  EXPECT_DOUBLE_EQ(fuseRange(-1.0, 2.0), 2.0);       // no lidar return
  EXPECT_DOUBLE_EQ(fuseRange(2.0, -1.0), 2.0);       // no face size
  EXPECT_LE(fuseRange(-1.0, -1.0), 0.0);
}
