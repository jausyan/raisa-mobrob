#include <gtest/gtest.h>
#include <cmath>
#include "waypoint_queue_.hpp"

TEST(waypoint_queue, headingsFollowTheRoute) {
  WaypointQueue q;
  q.addPoint(0, 0); q.addPoint(1, 0); q.addGoal(1, 1, 3.0);
  EXPECT_NEAR(q.at(0).yaw, 0.0, 1e-9);            // towards (1,0)
  EXPECT_NEAR(q.at(1).yaw, M_PI / 2, 1e-9);       // towards (1,1)
  EXPECT_DOUBLE_EQ(q.at(2).yaw, 3.0);             // explicit heading kept
}
TEST(waypoint_queue, clear) {
  WaypointQueue q; q.addPoint(0, 0); q.clear();
  EXPECT_TRUE(q.empty());
}
