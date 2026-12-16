#include <gtest/gtest.h>
#include "map_.hpp"

static ReemanMap tiny() {   // 4x2 image, row 0 = top: free free free occ / unk free free free
  ReemanMap m; m.width = 4; m.height = 2; m.resolution = 1.0; m.origin_x = 10; m.origin_y = 20;
  const uint8_t F[3] = {228, 235, 250}, O[3] = {17, 23, 37}, U[3] = {135, 204, 207};
  const uint8_t* px[8] = {F, F, F, O, U, F, F, F};
  for (auto p : px) m.rgb.insert(m.rgb.end(), p, p + 3);
  return m;
}
TEST(map, flipsRowsAndClassifies) {
  auto g = gridFromReemanMap(tiny(), 1.0, "map");
  EXPECT_EQ(g.info.origin.position.x, 10.0);
  EXPECT_EQ(g.data[1 * 4 + 3], CELL_OCCUPIED);   // image row 0 -> grid row 1 (top)
  EXPECT_EQ(g.data[0 * 4 + 0], CELL_UNKNOWN);
  EXPECT_EQ(g.data[0 * 4 + 1], CELL_FREE);
}
TEST(map, goalGate) {
  ReemanMap m; m.width = m.height = 40; m.resolution = 0.1;
  m.rgb.assign(40 * 40 * 3, 240);                       // all free
  for (int c = 0; c < 40; ++c) { m.rgb[(0 * 40 + c) * 3] = 17; m.rgb[(0 * 40 + c) * 3 + 1] = 23; m.rgb[(0 * 40 + c) * 3 + 2] = 37; }  // wall = top image row = grid y 3.9
  auto g = gridFromReemanMap(m, 1.0, "map");
  EXPECT_EQ(checkGoalOnMap(g, 2.0, 2.0, 0.25), "");
  EXPECT_NE(checkGoalOnMap(g, 2.0, 3.8, 0.25), "");     // beside the wall
  EXPECT_NE(checkGoalOnMap(g, 50.0, 2.0, 0.25), "");    // off the map
}
