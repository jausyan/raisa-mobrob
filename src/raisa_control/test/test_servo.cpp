#include <gtest/gtest.h>
#include <cmath>
#include "servo_.hpp"
#include "math_.hpp"

// closed loop: a face fixed in the world, a unicycle robot driven by the controller (plus 100 ms of sensing delay)
struct Sim {
  double rx = 0, ry = 0, ryaw = 0, fx = 3.0, fy = 0.6;
  double bearing() const { return wrapAngle(std::atan2(fy - ry, fx - rx) - ryaw); }
  double range() const { return std::hypot(fx - rx, fy - ry); }
  void move(double vx, double vth, double dt) { ryaw = wrapAngle(ryaw + vth * dt); rx += vx * std::cos(ryaw) * dt; ry += vx * std::sin(ryaw) * dt; }
};

TEST(servo, convergesToOneMetreAndHolds) {
  FaceServo s; Sim w; double t = 0;
  ServoOutput o;
  for (int i = 0; i < 600; ++i, t += 0.1) {
    ServoInput in; in.face = true; in.bearing = w.bearing(); in.range_valid = true; in.range = w.range(); in.t = t;
    o = s.step(in);
    EXPECT_LE(std::fabs(o.vx), s.params().max_vx + 1e-9);
    EXPECT_LE(std::fabs(o.vth), s.params().max_vth + 1e-9);
    w.move(o.vx, o.vth, 0.1);
  }
  EXPECT_EQ(o.phase, ServoPhase::ENGAGED);
  EXPECT_NEAR(w.range(), 1.0, 0.15);
  EXPECT_LT(std::fabs(w.bearing()), 4 * DEG2RAD);
}
TEST(servo, turnsBeforeDriving) {
  FaceServo s;
  ServoInput in; in.face = true; in.bearing = 40 * DEG2RAD; in.range_valid = true; in.range = 3.0; in.t = 0;
  ServoOutput o = s.step(in);
  EXPECT_EQ(o.phase, ServoPhase::ALIGN);
  EXPECT_DOUBLE_EQ(o.vx, 0.0);
  EXPECT_GT(o.vth, 0.0);                                         // face on the left -> turn left (+)
}
TEST(servo, neverDrivesIntoSomethingClose) {
  FaceServo s;
  ServoInput in; in.face = true; in.bearing = 0.0; in.range_valid = true; in.range = 3.0; in.free_ahead = 0.4; in.t = 0;
  ServoOutput o = s.step(in);
  EXPECT_EQ(o.phase, ServoPhase::APPROACH);
  EXPECT_DOUBLE_EQ(o.vx, 0.0);
}
TEST(servo, tooCloseDoesNotReverse) {
  FaceServo s;
  ServoInput in; in.face = true; in.bearing = 0.0; in.range_valid = true; in.range = 0.5; in.t = 0;
  ServoOutput o = s.step(in);
  EXPECT_EQ(o.phase, ServoPhase::ENGAGED);
  EXPECT_DOUBLE_EQ(o.vx, 0.0);
}
TEST(servo, shortLossKeepsTurningLongLossStops) {
  FaceServo s;
  ServoInput in; in.face = true; in.bearing = 30 * DEG2RAD; in.range_valid = true; in.range = 2.0; in.t = 0;
  s.step(in);
  ServoInput gone; gone.face = false; gone.t = 0.3;
  ServoOutput o = s.step(gone);
  EXPECT_GT(o.vth, 0.0);
  EXPECT_DOUBLE_EQ(o.vx, 0.0);
  gone.t = 2.0;
  o = s.step(gone);
  EXPECT_EQ(o.phase, ServoPhase::LOST);
  EXPECT_DOUBLE_EQ(o.vth, 0.0);
}
TEST(servo, noRangeNoApproach) {
  FaceServo s;
  ServoInput in; in.face = true; in.bearing = 0.0; in.range_valid = false; in.t = 0;
  ServoOutput o = s.step(in);
  EXPECT_DOUBLE_EQ(o.vx, 0.0);
  EXPECT_NE(o.phase, ServoPhase::ENGAGED);
}
