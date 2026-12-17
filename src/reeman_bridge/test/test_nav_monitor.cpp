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

TEST(nav_monitor, aDroppedPollWhileDrivingIsNotTheEnd) {
  NavMonitor m; std::string why;
  m.begin(0.0); m.onStatus(1, 0, 2.4); m.step(1.0, why);
  m.onStatus(6, 0, 0.0);                 // the bridge made up "idle" because one poll of the base failed
  EXPECT_EQ(m.step(5.0, why), NavEvent::NONE);
  EXPECT_EQ(m.step(5.3, why), NavEvent::NONE);
  m.onStatus(1, 0, 2.2);                 // the base is still driving
  EXPECT_EQ(m.step(5.5, why), NavEvent::NONE);
  m.onStatus(6, 0, 0.0);                 // another glitch later: the timer starts again
  EXPECT_EQ(m.step(9.0, why), NavEvent::NONE);
  m.onStatus(3, 0, 0.0);
  EXPECT_EQ(m.step(9.5, why), NavEvent::ARRIVED);
}
TEST(nav_monitor, idleThatStaysIsTheEnd) {
  NavMonitor m; std::string why;
  m.begin(0.0); m.onStatus(1, 0, 2.4); m.step(1.0, why);
  m.onStatus(6, 0, 0.0);
  EXPECT_EQ(m.step(5.0, why), NavEvent::NONE);
  EXPECT_EQ(m.step(6.0, why), NavEvent::NONE);
  EXPECT_EQ(m.step(7.1, why), NavEvent::FAILED);      // 2 s of idle in a row, 2.4 m away
  EXPECT_NE(why.find("2.4"), std::string::npos);
}
TEST(nav_monitor, idleNearTheGoalStillCountsAsArrival) {
  NavMonitor m; std::string why;
  m.begin(0.0); m.onStatus(1, 0, 0.3); m.step(1.0, why);
  m.onStatus(6, 0, 0.0);
  m.step(4.0, why);
  EXPECT_EQ(m.step(6.1, why), NavEvent::ARRIVED);
}
