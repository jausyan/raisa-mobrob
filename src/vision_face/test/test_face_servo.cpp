#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "face_servo_.hpp"

namespace
{
FacePose atBearing(double deg, double z) { FacePose p; p.z = z; p.x = -std::tan(deg * M_PI / 180) * z; return p; }

/// The Reeman base as measured: it ignores the size of the command, starts ~0.5 s late, turns ~0.9 rad/s while moving and
/// the total rotation of a pulse is 0.063 + 0.475 * duration (nothing below 0.15 s).
struct MeasuredBase
{
  double x = 0.0, y = 0.0, yaw = 0.0;
  struct Move { double start, end, rot_rate, lin_rate; };
  std::vector<Move> moves;
  double pulse_start = -1, last_vth = 0.0, last_vx = 0.0;
  void command(double t, double vx, double vth)
  {
    const bool on = vx != 0.0 || vth != 0.0, was_on = last_vx != 0.0 || last_vth != 0.0;
    if (on && !was_on) pulse_start = t;
    if (!on && was_on) {
      const double d = t - pulse_start;
      if (last_vth != 0.0 && d >= 0.15) {
        const double rot = (0.063 + 0.475 * d) * (last_vth > 0 ? 1 : -1);
        moves.push_back({pulse_start + 0.45, pulse_start + 0.45 + std::fabs(rot) / 0.9, rot > 0 ? 0.9 : -0.9, 0.0});
      } else if (last_vx != 0.0 && 0.63 * d - 0.112 > 0.0) {            // forward: 0.63 m/s * pulse - 0.112 m
        const double dist = 0.63 * d - 0.112;
        moves.push_back({pulse_start + 0.45, pulse_start + 0.45 + dist / 0.63, 0.0, last_vx > 0 ? 0.63 : -0.63});
      }
    }
    last_vx = vx;
    last_vth = vth;
  }
  void advance(double t, double dt)
  {
    for (const auto & m : moves) {
      if (t >= m.start && t < m.end) {
        yaw += m.rot_rate * dt;
        x += m.lin_rate * std::cos(yaw) * dt;
        y += m.lin_rate * std::sin(yaw) * dt;
      }
    }
  }
  bool moving(double t) const
  {
    for (const auto & m : moves) if (t >= m.start - 0.05 && t < m.end + 0.2) return true;
    return false;
  }
};
}  // namespace

TEST(Servo, PulseLengthFollowsTheMeasuredModelAndIsClamped)
{
  FaceServo s;
  EXPECT_NEAR(s.turnPulse(30 * M_PI / 180), 0.6, 1e-9);                   // large angle: capped (several steps)
  EXPECT_NEAR(s.turnPulse(8 * M_PI / 180), 0.2, 1e-9);                    // small angle: the 0.2 s minimum
  const double mid = s.turnPulse(18 * M_PI / 180);                        // 0.8 * 0.314 = 0.251 rad -> (0.251 - 0.063) / 0.475
  EXPECT_NEAR(mid, (0.8 * 18 * M_PI / 180 - 0.063) / 0.475, 1e-9);
  EXPECT_GT(mid, 0.2);
  EXPECT_LT(mid, 0.6);
}

TEST(Servo, TurnsTowardTheFaceWithTheRightSign)
{
  FaceServo s;
  auto c = s.step(atBearing(20, 1.5), 0.0);                                // face to the LEFT
  EXPECT_EQ(c.state, "ALIGN");
  EXPECT_GT(c.vth, 0.0);
  FaceServo r;
  c = r.step(atBearing(-20, 1.5), 0.0);
  EXPECT_LT(c.vth, 0.0);
  EXPECT_EQ(c.vx, 0.0);
}

TEST(Servo, ApulseRunsToItsEndThenStopsAndSettles)
{
  FaceServo s;
  auto c = s.step(atBearing(20, 1.5), 0.0);
  const double dur = s.turnPulse(20 * M_PI / 180);
  EXPECT_NE(c.vth, 0.0);
  c = s.step(atBearing(0, 1.5), dur * 0.5);                                // even if the camera now sees it centred, the pulse is finished
  EXPECT_NE(c.vth, 0.0);
  c = s.step(atBearing(20, 1.5), dur + 0.05);                              // pulse over: zero, and no new pulse during the settle time
  EXPECT_EQ(c.vth, 0.0);
  EXPECT_EQ(c.state, "SETTLE");
  c = s.step(atBearing(20, 1.5), dur + 0.8);
  EXPECT_EQ(c.vth, 0.0);
  c = s.step(atBearing(20, 1.5), dur + 1.2);                               // settled: the next step
  EXPECT_NE(c.vth, 0.0);
}

TEST(Servo, NoNewPulseWhileTheBaseIsStillMoving)
{
  FaceServo s;
  const auto c = s.step(atBearing(20, 1.5), 5.0, true, std::nullopt, false);
  EXPECT_EQ(c.vth, 0.0);
  EXPECT_EQ(c.state, "SETTLE");
}

TEST(Servo, InsideTheDeadbandNothingMoves)
{
  FaceServo s;
  const auto c = s.step(atBearing(5, 0.5), 0.0);               // 5 deg off but at face_dist: nothing to do
  EXPECT_EQ(c.vth, 0.0);
  EXPECT_EQ(c.vx, 0.0);
  EXPECT_EQ(c.state, "ON_TARGET");
}

TEST(Servo, ClosedLoopWithTheMeasuredBaseConvergesWithoutReversals)
{
  for (double start_deg : {35.0, -28.0, 12.0, 7.0}) {
    MeasuredBase base;
    FaceServo s;
    const double face_world = start_deg * M_PI / 180;                      // face direction in the world, robot yaw starts at 0
    double t = 0.0;
    int reversals = 0, pulses = 0;
    double last_dir = 0, max_abs_after = 0;
    bool entered = false;
    for (int i = 0; i < 1200; ++i, t += 0.05) {                            // 60 s at 20 Hz
      const double b = face_world - base.yaw;                              // perfect measurement (compensated geometry)
      const auto c = s.step(atBearing(b * 180 / M_PI, 1.5), t, true, std::nullopt, !base.moving(t));
      if (c.vth != 0.0 && base.last_vth == 0.0 && base.last_vx == 0.0) ++pulses;
      if (c.vth != 0.0) {
        const double dir = c.vth > 0 ? 1 : -1;
        if (last_dir != 0 && dir != last_dir) ++reversals;
        last_dir = dir;
      }
      base.command(t, c.vx, c.vth);
      base.advance(t, 0.05);
      if (std::fabs(face_world - base.yaw) < 6.0 * M_PI / 180) entered = true;
      if (entered && t > 20) max_abs_after = std::max(max_abs_after, std::fabs(face_world - base.yaw));
    }
    EXPECT_LT(std::fabs(face_world - base.yaw), 6.0 * M_PI / 180) << "start " << start_deg;
    EXPECT_EQ(reversals, 0) << "start " << start_deg;
    EXPECT_LE(pulses, 4) << "start " << start_deg;
    EXPECT_LT(max_abs_after, 6.5 * M_PI / 180) << "start " << start_deg;    // and it stays there
  }
}

TEST(Servo, ForwardCanBeSwitchedOff)
{
  ServoParams p;
  p.fwd_enabled = false;
  FaceServo s(p);
  ServoCommand c;
  for (int i = 0; i < 100; ++i) c = s.step(atBearing(0, 2.0), i * 0.05);
  EXPECT_EQ(c.vx, 0.0);
  EXPECT_EQ(c.state, "ON_TARGET");
}

TEST(Servo, ForwardPulseLengthFollowsTheMeasuredModel)
{
  FaceServo s;
  EXPECT_NEAR(s.forwardPulse(0.01), 0.25, 1e-9);                      // tiny error: the minimum pulse
  EXPECT_NEAR(s.forwardPulse(5.0), 0.45, 1e-9);                       // far: capped, several steps
  const double d = s.forwardPulse(0.2);                               // aims at 80%: 0.16 m -> (0.16 + 0.112) / 0.63
  EXPECT_NEAR(d, (0.8 * 0.2 + 0.112) / 0.63, 1e-9);
  EXPECT_NEAR(0.63 * d - 0.112, 0.16, 1e-9);                          // and the model really gives those 16 cm
}

// the whole approach on the measured base: turn to the face, drive up to face_dist, stop, never push into the person
TEST(Servo, ClosedLoopApproachReachesFaceDistWithoutOvershoot)
{
  for (const auto & start : std::vector<std::pair<double, double>>{{2.0, 0.0}, {2.5, 1.0}, {1.2, -0.4}, {3.0, 0.3}}) {
    MeasuredBase base;
    ServoParams pp;
    pp.fwd_raw = false;                                               // the pulse model is what this base simulation represents
    FaceServo s(pp);
    const double fx = start.first, fy = start.second;                  // face (map), robot at the origin facing +x
    double t = 0.0, min_dist = 1e9;
    for (int i = 0; i < 2400; ++i, t += 0.05) {                       // 120 s
      const double dx = fx - base.x, dy = fy - base.y;
      const double dist = std::hypot(dx, dy);
      const double b = std::atan2(std::sin(std::atan2(dy, dx) - base.yaw), std::cos(std::atan2(dy, dx) - base.yaw));
      FacePose p;
      p.z = dist * std::cos(b);
      p.x = -dist * std::sin(b);
      const auto c = s.step(p, t, true, std::nullopt, !base.moving(t));
      base.command(t, c.vx, c.vth);
      base.advance(t, 0.05);
      min_dist = std::min(min_dist, std::hypot(fx - base.x, fy - base.y));
    }
    const double dist = std::hypot(fx - base.x, fy - base.y);
    const double b = std::atan2(std::sin(std::atan2(fy - base.y, fx - base.x) - base.yaw), std::cos(std::atan2(fy - base.y, fx - base.x) - base.yaw));
    EXPECT_NEAR(dist, 0.5, 0.10) << "face at (" << fx << ", " << fy << ")";
    EXPECT_GE(min_dist, 0.5 - 0.08) << "pushed too close";
    EXPECT_LT(std::fabs(b), 7.0 * M_PI / 180);
  }
}

TEST(Servo, ForwardPulseWhenEnabledAlignedAndClear)
{
  ServoParams p;
  p.fwd_enabled = true;
  p.fwd_raw = false;
  FaceServo s(p);
  auto c = s.step(atBearing(0, 2.0), 0.0);
  EXPECT_EQ(c.state, "APPROACH");
  EXPECT_GT(c.vx, 0.0);
  EXPECT_EQ(c.vth, 0.0);
  FaceServo blocked(p);
  c = blocked.step(atBearing(0, 2.0), 0.0, false);
  EXPECT_EQ(c.vx, 0.0);
  EXPECT_EQ(c.state, "BLOCKED");
  FaceServo off_axis(p);
  c = off_axis.step(atBearing(12, 2.0), 0.0);              // not aligned: turn first, never drive
  EXPECT_EQ(c.vx, 0.0);
  EXPECT_NE(c.vth, 0.0);
  FaceServo at_goal(p);
  c = at_goal.step(atBearing(0, 0.52), 0.0);               // within dist_tol of face_dist
  EXPECT_EQ(c.vx, 0.0);
}

TEST(Servo, ShortLossDoesNothingLongLossRecoversThenGivesUp)
{
  ServoParams p;
  p.fwd_enabled = false;                                    // this test is about the turn toward the last-seen spot
  FaceServo s(p);
  for (int i = 0; i < 10; ++i) s.step(atBearing(0, 1.0), i * 0.05);
  auto c = s.step(std::nullopt, 0.8);                       // 0.35 s after the last sighting: still within lost_timeout
  EXPECT_EQ(c.state, "HOLD");
  EXPECT_EQ(c.vth, 0.0);
  const RecoveryTarget r{1.0, 1.0};                         // last seen 45 deg to the left
  c = s.step(std::nullopt, 3.0, true, r);
  EXPECT_EQ(c.state, "RECOVER");
  EXPECT_GT(c.vth, 0.0);                                    // turns toward where it was seen
  c = s.step(std::nullopt, 20.0, true, r);                  // past recovery_timeout
  EXPECT_EQ(c.state, "LOST");
  EXPECT_EQ(c.vth, 0.0);
}

TEST(Servo, RecoveryOffMeansLost)
{
  ServoParams p;
  p.recovery = false;
  FaceServo s(p);
  for (int i = 0; i < 10; ++i) s.step(atBearing(0, 1.0), i * 0.05);
  const auto c = s.step(std::nullopt, 3.0, true, RecoveryTarget{1.0, 1.0});
  EXPECT_EQ(c.state, "LOST");
}

TEST(Servo, SearchBeforeAnyFaceIsIdle)
{
  FaceServo s;
  const auto c = s.step(std::nullopt, 0.0);
  EXPECT_EQ(c.vx, 0.0);
  EXPECT_EQ(c.vth, 0.0);
  EXPECT_EQ(c.state, "SEARCH");
}

TEST(Guard, NearestInCone)
{
  const std::vector<std::pair<float, float>> pts = {{1.5f, 0.f}, {0.05f, 0.f}, {0.f, 0.4f}, {-1.f, 0.f}};
  EXPECT_NEAR(nearestInCone(pts, 0, 0, 0.0, 15 * M_PI / 180), 1.5, 1e-6);       // body noise, side and rear points ignored
  EXPECT_NEAR(nearestInCone(pts, 0, 0, 0.0, 100 * M_PI / 180), 0.4, 1e-6);
  EXPECT_DOUBLE_EQ(nearestInCone({}, 0, 0, 0.0, 0.3), 5.0);
  EXPECT_DOUBLE_EQ(nearestInCone({{2.f, 0.f}}, 0, 0, M_PI, 0.3), 5.0);         // robot looks the other way
}

TEST(Guard, ForwardAllowedRules)
{
  EXPECT_FALSE(forwardAllowed(std::nullopt, 1.0));      // no lidar: fail safe
  EXPECT_FALSE(forwardAllowed(0.2, 0.3));               // hard stop
  EXPECT_TRUE(forwardAllowed(0.9, 1.0));                // the person themself at ~face distance
  EXPECT_FALSE(forwardAllowed(0.4, 1.5));               // something clearly between robot and face
  EXPECT_TRUE(forwardAllowed(5.0, 1.0));                // empty cone
}

// ---- raw mode: plain proportional speed for the distance ----
TEST(ServoRaw, SpeedRampsUpIsCappedAndProportionalNearTheTarget)
{
  FaceServo s;
  auto c = s.step(atBearing(0, 2.0), 0.0);
  EXPECT_EQ(c.state, "APPROACH");
  EXPECT_LE(c.vx, 0.10 * 0.05 + 1e-9);                       // ramped, not a step
  for (int i = 1; i < 400; ++i) c = s.step(atBearing(0, 2.0), i * 0.05);
  EXPECT_NEAR(c.vx, 0.08, 1e-9);                             // max_vx
  FaceServo near;
  for (int i = 0; i < 400; ++i) c = near.step(atBearing(0, 0.62), i * 0.05);   // 0.12 m to go: kp * err = 0.036
  EXPECT_NEAR(c.vx, 0.30 * 0.12, 1e-6);
  FaceServo done;
  for (int i = 0; i < 100; ++i) c = done.step(atBearing(0, 0.55), i * 0.05);    // inside dist_tol (0.06): stays put
  EXPECT_EQ(c.vx, 0.0);
  EXPECT_EQ(c.state, "ON_TARGET");
}

TEST(ServoRaw, NeverDrivesBackwardsAndHonoursTheGuard)
{
  FaceServo s;
  ServoCommand c;
  for (int i = 0; i < 200; ++i) c = s.step(atBearing(0, 0.3), i * 0.05);        // closer than face_dist: no reverse
  EXPECT_EQ(c.vx, 0.0);
  FaceServo g;
  for (int i = 0; i < 100; ++i) c = g.step(atBearing(0, 2.0), i * 0.05, false);
  EXPECT_EQ(c.vx, 0.0);
  EXPECT_EQ(c.state, "BLOCKED");
}

TEST(ServoRaw, StopsAtOnceBeforeTurningAndOnlyTurnsOnceTheBaseHasStopped)
{
  FaceServo s;
  ServoCommand c;
  double t = 0.0;
  for (int i = 0; i < 200; ++i, t += 0.05) c = s.step(atBearing(0, 2.0), t);      // up to speed
  EXPECT_GT(c.vx, 0.05);
  c = s.step(atBearing(20, 2.0), t, true, std::nullopt, false);                  // the face is now 20 deg off, the base still rolls
  t += 0.05;
  EXPECT_EQ(c.vx, 0.0);                                                          // speed cut at once
  EXPECT_EQ(c.vth, 0.0);                                                         // no turn while it is still moving
  for (int i = 0; i < 20; ++i, t += 0.05) c = s.step(atBearing(20, 2.0), t, true, std::nullopt, false);
  EXPECT_EQ(c.vth, 0.0);
  EXPECT_EQ(c.state, "SETTLE");
  c = s.step(atBearing(20, 2.0), t, true, std::nullopt, true);                   // stopped: now the turn pulse
  EXPECT_NE(c.vth, 0.0);
  EXPECT_EQ(c.vx, 0.0);
}

TEST(ServoRaw, ReachingTheTargetOrAGuardBlockZeroesTheSpeedImmediately)
{
  FaceServo s;
  ServoCommand c;
  double t = 0.0;
  for (int i = 0; i < 200; ++i, t += 0.05) c = s.step(atBearing(0, 2.0), t);
  EXPECT_GT(c.vx, 0.05);
  c = s.step(atBearing(0, 0.52), t);                                             // within dist_tol of face_dist
  EXPECT_EQ(c.vx, 0.0);
  FaceServo g;
  for (int i = 0; i < 200; ++i) c = g.step(atBearing(0, 2.0), i * 0.05);
  c = g.step(atBearing(0, 2.0), 10.0, false);                                    // the lidar guard says no
  EXPECT_EQ(c.vx, 0.0);
  EXPECT_EQ(c.state, "BLOCKED");
}

TEST(ServoRaw, WaitsForTheSettleTimeAfterATurnBeforeDriving)
{
  FaceServo s;
  auto c = s.step(atBearing(20, 2.0), 0.0);                                      // turn pulse
  const double dur = s.turnPulse(20 * M_PI / 180);
  c = s.step(atBearing(0, 2.0), dur + 0.05);                                     // aligned now, but the base has not settled
  EXPECT_EQ(c.vx, 0.0);
  EXPECT_EQ(c.state, "SETTLE");
  c = s.step(atBearing(0, 2.0), dur + 1.2);
  EXPECT_EQ(c.state, "APPROACH");
}
