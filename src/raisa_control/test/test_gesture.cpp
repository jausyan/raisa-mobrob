#include <gtest/gtest.h>
#include "gesture_.hpp"

TEST(GestureTest, ParseJson) {
    GestureState gs;
    ASSERT_TRUE(parseGestureJson(
        R"({"stamp":12.5,"gesture":"open_palm","raw_gesture":"open_palm","present":true,"stable":true,"x":0.7,"y":0.4,"bearing_rad":0.25,"hold_s":0.6})",
        gs));
    EXPECT_DOUBLE_EQ(gs.stamp, 12.5);
    EXPECT_EQ(gs.gesture, "open_palm");
    EXPECT_TRUE(gs.present);
    EXPECT_TRUE(gs.stable);
    EXPECT_DOUBLE_EQ(gs.x, 0.7);
    EXPECT_DOUBLE_EQ(gs.bearing_rad, 0.25);

    EXPECT_FALSE(parseGestureJson("not json", gs));
    EXPECT_FALSE(parseGestureJson("[1,2,3]", gs));
}

TEST(GestureTest, TriggerHoldReleaseAndCooldown) {
    GestureTrigger trig(3.0, true);
    GestureState gs;
    gs.gesture = "open_palm";
    gs.present = true;
    gs.stable = false;

    EXPECT_EQ(trig.step(gs, 0.1, 1.0, 10.0), "");

    gs.stable = true;
    // Stale message rejected
    EXPECT_EQ(trig.step(gs, 1.5, 1.0, 10.5), "");
    // Fresh stable message fires once
    EXPECT_EQ(trig.step(gs, 0.1, 1.0, 11.0), "open_palm");
    // Holding the same gesture does not re-fire
    EXPECT_EQ(trig.step(gs, 0.1, 1.0, 12.0), "");

    // Switching to a different gesture (e.g. fist) fires immediately
    GestureState fist = gs;
    fist.gesture = "fist";
    EXPECT_EQ(trig.step(fist, 0.1, 1.0, 12.5), "fist");

    // Mark done at t=15.0; even after release, cooldown blocks until t=18.0
    trig.markDone(15.0);
    GestureState none;
    EXPECT_EQ(trig.step(none, 0.1, 1.0, 15.5), "");
    EXPECT_EQ(trig.step(fist, 0.1, 1.0, 16.5), "");
    EXPECT_EQ(trig.step(none, 0.1, 1.0, 17.0), "");
    EXPECT_EQ(trig.step(fist, 0.1, 1.0, 18.1), "fist");
}

TEST(GestureTest, ResolveAction) {
    std::unordered_map<std::string, std::string> actions = {
        {"open_palm", "approach"},
        {"fist", "stop"},
        {"victory", "home"},
    };
    EXPECT_EQ(resolveGestureAction("open_palm", actions), "approach");
    EXPECT_EQ(resolveGestureAction("fist", actions), "stop");
    EXPECT_EQ(resolveGestureAction("point", actions), "none");
    EXPECT_EQ(resolveGestureAction("", actions), "none");
}

