#include <gtest/gtest.h>
#include <limits>
#include "base_cmd_.hpp"

TEST(BaseCmd, TurnDirectionAndClamps) {
    BaseCmdLimits l;
    auto t = clampTurn(12.0, 0.2, l);
    EXPECT_FALSE(t.stop); EXPECT_EQ(t.direction, 1); EXPECT_DOUBLE_EQ(t.angle_deg, 12.0); EXPECT_DOUBLE_EQ(t.speed, 0.2);
    t = clampTurn(-30.0, 0.5, l);
    EXPECT_EQ(t.direction, 0); EXPECT_DOUBLE_EQ(t.angle_deg, 30.0);
    t = clampTurn(170.0, 5.0, l);                          // far too big: clamped
    EXPECT_DOUBLE_EQ(t.angle_deg, 60.0); EXPECT_DOUBLE_EQ(t.speed, 0.6);
    t = clampTurn(10.0, 0.0, l);
    EXPECT_DOUBLE_EQ(t.speed, 0.05);
}

TEST(BaseCmd, MoveDirectionAndClamps) {
    BaseCmdLimits l;
    auto m = clampMove(8.0, 0.1, l);
    EXPECT_FALSE(m.stop); EXPECT_EQ(m.direction, 1); EXPECT_DOUBLE_EQ(m.distance_cm, 8.0);
    m = clampMove(-20.0, 0.2, l);
    EXPECT_EQ(m.direction, 0); EXPECT_DOUBLE_EQ(m.distance_cm, 20.0);
    m = clampMove(500.0, 3.0, l);
    EXPECT_DOUBLE_EQ(m.distance_cm, 30.0); EXPECT_DOUBLE_EQ(m.speed, 0.2);
}

TEST(BaseCmd, ZeroAndGarbageMeanStop) {
    BaseCmdLimits l;
    EXPECT_TRUE(clampTurn(0.0, 0.5, l).stop);
    EXPECT_TRUE(clampMove(0.0, 0.1, l).stop);
    EXPECT_TRUE(clampTurn(std::numeric_limits<double>::quiet_NaN(), 0.5, l).stop);
    EXPECT_TRUE(clampMove(1.0, std::numeric_limits<double>::infinity(), l).stop);
}

TEST(BaseCmd, AngleAndDistanceAreWholeNumbers) {
    BaseCmdLimits l;
    EXPECT_DOUBLE_EQ(clampTurn(12.6, 0.2, l).angle_deg, 13.0);
    EXPECT_DOUBLE_EQ(clampTurn(-4.4, 0.2, l).angle_deg, 4.0);
    EXPECT_DOUBLE_EQ(clampMove(16.6, 0.1, l).distance_cm, 17.0);
    EXPECT_FALSE(clampTurn(0.6, 0.2, l).stop);               // rounds to 1 deg, not to a stop
}
