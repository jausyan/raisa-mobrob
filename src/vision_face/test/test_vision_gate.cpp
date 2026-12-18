#include <gtest/gtest.h>
#include "vision_gate_.hpp"

TEST(VisionGate, ParsesCommandsInAnyFormat) {
    EXPECT_EQ(VisionGate::parseCommand("NAV-GO:VISION-PAUSE"), GateCmd::PAUSE);
    EXPECT_EQ(VisionGate::parseCommand("UAV-GO:vision-pause"), GateCmd::PAUSE);
    EXPECT_EQ(VisionGate::parseCommand("NAV-DONE:VISION-RESUME"), GateCmd::RESUME);
    EXPECT_EQ(VisionGate::parseCommand("activate"), GateCmd::RESUME);
    EXPECT_EQ(VisionGate::parseCommand("pause resume"), GateCmd::PAUSE);   // when in doubt: hold still
    EXPECT_EQ(VisionGate::parseCommand("hello"), GateCmd::NONE);
    EXPECT_EQ(VisionGate::parseCommand(""), GateCmd::NONE);
}

TEST(VisionGate, ParsesTheNavStatusRes) {
    EXPECT_EQ(VisionGate::parseRes(R"({"res":1,"reason":0,"dist":2.0})"), 1);
    EXPECT_EQ(VisionGate::parseRes(R"({"reason":0, "res": 3 ,"dist":0.0})"), 3);
    EXPECT_EQ(VisionGate::parseRes("garbage"), -1);
    EXPECT_EQ(VisionGate::parseRes(R"({"res":"x"})"), -1);
}

TEST(VisionGate, HoldsWhileNavigatingAndReleasesAfterTheDelay) {
    VisionGate g;
    EXPECT_FALSE(g.paused(0.0));
    g.onGoal(1.0);
    EXPECT_TRUE(g.paused(1.0));                       // at once, before any status arrives
    g.onNavStatus(6, 1.2);                            // accepted, not yet moving
    EXPECT_TRUE(g.paused(1.3));
    g.onNavStatus(1, 2.0);
    EXPECT_TRUE(g.paused(5.0));
    g.onNavStatus(3, 9.0);                            // arrived
    EXPECT_TRUE(g.paused(9.5));                       // the base is still settling
    EXPECT_FALSE(g.paused(10.1));                     // released: the last alignment may start
    EXPECT_STREQ(g.reason(10.1), "OPEN");
}

TEST(VisionGate, AnOldFinishedStatusRightAfterANewGoalIsIgnored) {
    VisionGate g;
    g.onGoal(10.0);
    g.onNavStatus(3, 10.1);                           // the previous goal's "finished" is still on the topic
    EXPECT_TRUE(g.paused(10.5));
    g.onNavStatus(1, 11.0);
    g.onNavStatus(3, 14.0);
    EXPECT_TRUE(g.paused(14.2));
    EXPECT_FALSE(g.paused(15.5));
}

TEST(VisionGate, NavigationStartedElsewhereHoldsToo) {
    VisionGate g;                                     // goal from the web UI / patrol: only the status shows it
    g.onNavStatus(1, 3.0);
    EXPECT_TRUE(g.paused(3.1));
    g.onNavStatus(3, 6.0);
    EXPECT_FALSE(g.paused(7.5));
}

TEST(VisionGate, ALostStatusNeverFreezesTheVisionForEver) {
    VisionGate g;
    g.onGoal(0.0);
    g.onNavStatus(1, 1.0);
    EXPECT_TRUE(g.paused(4.0));
    EXPECT_FALSE(g.paused(7.0));                      // status silent for > 5 s (bridge gone)
    VisionGate h;
    h.onGoal(0.0);                                    // no status at all
    EXPECT_TRUE(h.paused(100.0));
    EXPECT_FALSE(h.paused(601.0));                    // max_hold_s
}

TEST(VisionGate, CommandHoldsUntilResumeWhateverTheNavigationDoes) {
    VisionGate g;
    g.onCommand(VisionGate::parseCommand("NAV-GO:VISION-PAUSE"));
    EXPECT_TRUE(g.paused(0.0));
    EXPECT_STREQ(g.reason(0.0), "COMMAND");
    g.onGoal(1.0); g.onNavStatus(1, 2.0); g.onNavStatus(3, 5.0);
    EXPECT_TRUE(g.paused(20.0));                      // still held by the command
    g.onCommand(VisionGate::parseCommand("NAV-DONE:VISION-RESUME"));
    EXPECT_FALSE(g.paused(20.0));
}

TEST(VisionGate, NavGateCanBeSwitchedOff) {
    GateParams p; p.nav_gate = false;
    VisionGate g(p);
    g.onGoal(0.0); g.onNavStatus(1, 1.0);
    EXPECT_FALSE(g.paused(2.0));
    g.onCommand(GateCmd::PAUSE);
    EXPECT_TRUE(g.paused(2.0));                       // the command still works
}
