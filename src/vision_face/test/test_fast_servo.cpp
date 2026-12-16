#include <gtest/gtest.h>
#include <cmath>
#include "fast_servo_.hpp"

namespace
{
constexpr double kDeg = M_PI / 180.0;

FacePose at(double bearing_deg, double z)
{
  FacePose p;
  p.z = z;
  p.x = -z * std::tan(bearing_deg * kDeg);
  return p;
}

// the base as measured: starts 0.5 s after the command, overshoots by the tabulated amount, ~0.6 x peak rate on average
struct Base
{
  double x = 0, y = 0, yaw = 0;
  struct M { double start, end, rot, lin; };
  std::vector<M> moves;
  FastParams p;
  void turn(double t, double deg, double speed)
  {
    const double total = std::fabs(deg) + interpolate(p.turn_overshoot_deg, speed);
    const double rate = 0.6 * 110.0 * speed;                                   // deg/s
    moves.push_back({t + 0.5, t + 0.5 + total / rate, (deg > 0 ? 1 : -1) * rate * kDeg, 0});
  }
  void move(double t, double cm, double speed)
  {
    const double total = std::fabs(cm) + interpolate(p.move_overshoot_cm, speed);
    const double rate = 0.6 * 200.0 * speed;                                   // cm/s
    moves.push_back({t + 0.5, t + 0.5 + total / rate, 0, (cm > 0 ? 1 : -1) * rate / 100.0});
  }
  void advance(double t, double dt)
  {
    for (const auto & m : moves) {
      if (t >= m.start && t < m.end) {
        yaw += m.rot * dt;
        x += m.lin * std::cos(yaw) * dt;
        y += m.lin * std::sin(yaw) * dt;
      }
    }
  }
  bool moving(double t) const
  {
    for (const auto & m : moves) if (t >= m.start - 0.05 && t < m.end + 0.4) return true;
    return false;
  }
};
}  // namespace

TEST(Interpolate, TableAndExtrapolation)
{
  const std::vector<std::pair<double, double>> t{{0.2, 3.2}, {0.5, 9.1}, {1.0, 21.0}};
  EXPECT_NEAR(interpolate(t, 0.2), 3.2, 1e-9);
  EXPECT_NEAR(interpolate(t, 0.35), 6.15, 1e-9);
  EXPECT_NEAR(interpolate(t, 1.0), 21.0, 1e-9);
  EXPECT_GT(interpolate(t, 1.2), 21.0);
}

TEST(Fast, TurnSubtractsTheMeasuredOvershootAndPicksSpeedBySize)
{
  FastServo s;
  auto c = s.step(at(8.0, 0.5), 0.0);                                         // small error: slow, 8 - 3.2
  EXPECT_EQ(c.kind, FastCommand::Kind::TURN);
  EXPECT_NEAR(c.value, 8.0 - 3.2, 1e-6);
  EXPECT_DOUBLE_EQ(c.speed, 0.2);
  EXPECT_EQ(c.state, "ALIGN");
  FastServo f;
  c = f.step(at(-30.0, 0.5), 0.0);                                            // big error to the right: fast, 30 - 9.1
  EXPECT_NEAR(c.value, -(30.0 - 9.1), 1e-6);
  EXPECT_DOUBLE_EQ(c.speed, 0.5);
}

TEST(Fast, InsideTheDeadbandAtFaceDistNothingHappens)
{
  FastServo s;
  const auto c = s.step(at(4.0, 0.52), 0.0);
  EXPECT_EQ(c.kind, FastCommand::Kind::NONE);
  EXPECT_EQ(c.state, "ON_TARGET");
}

TEST(Fast, MoveSubtractsOvershootAndIsCapped)
{
  FastServo s;
  auto c = s.step(at(0, 0.7), 0.0);                                           // 20 cm to go: slow (0.1), 20 - 3.4
  EXPECT_EQ(c.kind, FastCommand::Kind::MOVE);
  EXPECT_NEAR(c.value, 20.0 - 3.4, 1e-6);
  EXPECT_DOUBLE_EQ(c.speed, 0.1);
  FastServo f;
  c = f.step(at(0, 3.0), 0.0);                                                // far: fast, capped
  EXPECT_DOUBLE_EQ(c.speed, 0.2);
  EXPECT_NEAR(c.value, 25.0, 1e-9);
  FastServo n;
  c = n.step(at(0, 0.5 + 0.07), 0.0);                                         // 7 cm: 7 - 3.4 = 3.6 cm
  EXPECT_NEAR(c.value, 3.6, 1e-6);
}

TEST(Fast, NeverMovesBackwardsAndHonoursTheGuard)
{
  FastServo s;
  EXPECT_EQ(s.step(at(0, 0.3), 0.0).kind, FastCommand::Kind::NONE);           // closer than face_dist: stays
  FastServo g;
  const auto c = g.step(at(0, 2.0), 0.0, false);
  EXPECT_EQ(c.kind, FastCommand::Kind::NONE);
  EXPECT_EQ(c.state, "BLOCKED");
}

TEST(Fast, OneCommandThenWaitsUntilTheBaseIsDoneAndStill)
{
  FastServo s;
  EXPECT_EQ(s.step(at(20.0, 1.0), 0.0).kind, FastCommand::Kind::TURN);
  EXPECT_EQ(s.step(at(20.0, 1.0), 0.5).kind, FastCommand::Kind::NONE);        // busy: never a second command on top of the first
  EXPECT_EQ(s.step(at(20.0, 1.0), 1.2).kind, FastCommand::Kind::NONE);
  EXPECT_EQ(s.step(at(20.0, 1.0), 1.4, true, std::nullopt, false).state, "SETTLE");   // time is up but the base still rolls
  EXPECT_EQ(s.step(at(20.0, 1.0), 1.5, true, std::nullopt, true).kind, FastCommand::Kind::TURN);
}

TEST(Fast, TurnsBeforeItMoves)
{
  FastServo s;
  EXPECT_EQ(s.step(at(15.0, 2.0), 0.0).kind, FastCommand::Kind::TURN);
  EXPECT_EQ(s.step(at(1.0, 2.0), 2.0).kind, FastCommand::Kind::MOVE);
}

TEST(Fast, ShortLossHoldsLongLossRecoversThenGivesUp)
{
  FastServo s;
  s.step(at(0, 0.5), 0.0);
  EXPECT_EQ(s.step(std::nullopt, 0.3).state, "HOLD");
  RecoveryTarget r;
  r.fwd = 1.0;
  r.left = 0.5;
  const auto c = s.step(std::nullopt, 1.0, true, r);
  EXPECT_EQ(c.kind, FastCommand::Kind::TURN);
  EXPECT_GT(c.value, 0.0);                                                     // the last-seen spot is on the left
  EXPECT_EQ(c.state, "RECOVER");
  FastServo g;
  g.step(at(0, 0.5), 0.0);
  EXPECT_EQ(g.step(std::nullopt, 12.0, true, r).state, "LOST");
  FastServo n;
  EXPECT_EQ(n.step(std::nullopt, 1.0).state, "SEARCH");
}

// the whole loop on the measured base: converges in a few commands, never reverses, never closer than face_dist - margin
TEST(Fast, ClosedLoopReachesTheFaceFastWithoutHunting)
{
  for (const auto & start : std::vector<std::pair<double, double>>{{2.0, 0.0}, {2.5, 1.0}, {1.2, -0.5}, {3.0, 0.3}, {0.9, 0.12}}) {
    Base base;
    FastServo s;
    const double fx = start.first, fy = start.second;
    double t = 0.0, min_dist = 1e9, last_sign = 0;
    int turns = 0, moves = 0, reversals = 0;
    double reached_at = -1;
    for (int i = 0; i < 1200; ++i, t += 0.05) {
      const double dx = fx - base.x, dy = fy - base.y, dist = std::hypot(dx, dy);
      const double b = std::atan2(std::sin(std::atan2(dy, dx) - base.yaw), std::cos(std::atan2(dy, dx) - base.yaw));
      FacePose p;
      p.z = dist * std::cos(b);
      p.x = -dist * std::sin(b);
      const auto c = s.step(p, t, true, std::nullopt, !base.moving(t));
      if (c.kind == FastCommand::Kind::TURN) {
        base.turn(t, c.value, c.speed);
        ++turns;
        const double sg = c.value > 0 ? 1 : -1;
        if (last_sign != 0 && sg != last_sign) ++reversals;
        last_sign = sg;
      } else if (c.kind == FastCommand::Kind::MOVE) {
        base.move(t, c.value, c.speed);
        ++moves;
      } else if (c.state == "ON_TARGET" && reached_at < 0) {
        reached_at = t;
      }
      base.advance(t, 0.05);
      min_dist = std::min(min_dist, std::hypot(fx - base.x, fy - base.y));
    }
    const double dist = std::hypot(fx - base.x, fy - base.y);
    const double b = std::atan2(std::sin(std::atan2(fy - base.y, fx - base.x) - base.yaw), std::cos(std::atan2(fy - base.y, fx - base.x) - base.yaw));
    EXPECT_NEAR(dist, 0.5, 0.08) << "face at (" << fx << ", " << fy << ")";
    EXPECT_LT(std::fabs(b), 6.0 * kDeg) << "face at (" << fx << ", " << fy << ")";
    EXPECT_GE(min_dist, 0.5 - 0.08) << "pushed too close";
    EXPECT_LE(turns, 5) << "face at (" << fx << ", " << fy << ")";
    EXPECT_LE(moves, 8) << "face at (" << fx << ", " << fy << ")";
    EXPECT_EQ(reversals, 0) << "face at (" << fx << ", " << fy << ")";
    EXPECT_GE(reached_at, 0.0);
    EXPECT_LT(reached_at, 25.0) << "face at (" << fx << ", " << fy << ")";
  }
}
