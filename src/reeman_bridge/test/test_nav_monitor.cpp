#include <gtest/gtest.h>
#include "nav_monitor_.hpp"

TEST(nav_monitor, staleDoneIgnoredThenArrives) {
  NavMonitor m; std::string why;
  m.onStatus(3, 0, 0.0);                 // leftover from the previous goal
  m.begin(0.0);
  EXPECT_EQ(m.step(0.5, why), NavEvent::NONE);
  m.onStatus(1, 0, 3.0);
  EXPECT_EQ(m.step(1.0, why), NavEvent::STARTED);
  m.onStatus(3, 0, 0.0);
  EXPECT_EQ(m.step(5.0, why), NavEvent::ARRIVED);
}
TEST(nav_monitor, stoppedFarIsFailure) {
  NavMonitor m; std::string why;
  m.begin(0.0); m.onStatus(1, 0, 4.0); m.step(1.0, why);
  m.onStatus(4, 0, 0.0);
  EXPECT_EQ(m.step(3.0, why), NavEvent::FAILED);
  EXPECT_FALSE(why.empty());
}
TEST(nav_monitor, stoppedNearIsArrival) {
  NavMonitor m; std::string why;
  m.begin(0.0); m.onStatus(1, 0, 0.3); m.step(1.0, why);
  m.onStatus(4, 0, 0.0);
  EXPECT_EQ(m.step(3.0, why), NavEvent::ARRIVED);
}
TEST(nav_monitor, refusedAndNeverStarted) {
  NavMonitor m; std::string why;
  m.begin(0.0); m.onStatus(6, 2, 0.0);
  EXPECT_EQ(m.step(0.5, why), NavEvent::FAILED);
  m.begin(10.0); m.onStatus(6, 0, 0.0);
  EXPECT_EQ(m.step(30.0, why), NavEvent::FAILED);
}
