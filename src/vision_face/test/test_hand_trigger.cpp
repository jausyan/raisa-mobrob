#include <gtest/gtest.h>
#include "hand_trigger_.hpp"

static HandReading kertas(double c = 0.95) { HandReading r; r.ok = true; r.present = true; r.label = "Kertas"; r.confidence = c; return r; }
static HandReading other(const char *l) { HandReading r; r.ok = true; r.present = true; r.label = l; r.confidence = 0.99; return r; }
static HandReading none() { HandReading r; r.ok = true; return r; }

TEST(HandJson, ParsesPresentAndAbsent) {
    HandReading a = parseHandJson(R"({"stamp":12.3,"present":true,"label":"Kertas","confidence":0.97})");
    EXPECT_TRUE(a.ok); EXPECT_TRUE(a.present); EXPECT_EQ(a.label, "Kertas"); EXPECT_NEAR(a.confidence, 0.97, 1e-9);
    HandReading b = parseHandJson(R"({"stamp":12.4,"present":false})");
    EXPECT_TRUE(b.ok); EXPECT_FALSE(b.present);
    EXPECT_FALSE(parseHandJson("garbage").ok);
    EXPECT_FALSE(parseHandJson(R"({"present":true})").ok);          // present without a label
}

TEST(HandTrigger, FiresOnceAfterTheHoldTime) {
    HandTrigger t;                                                   // 0.7 s, KERTAS
    int fired = 0;
    for (int i = 0; i <= 20; i++) if (t.step(kertas(), i * 0.1)) fired++;   // 2 s of paper at 10 Hz
    EXPECT_EQ(fired, 1);
}

TEST(HandTrigger, TooShortOrWrongClassNeverFires) {
    HandTrigger t;
    for (int i = 0; i < 5; i++) EXPECT_FALSE(t.step(kertas(), i * 0.1));   // 0.4 s
    EXPECT_FALSE(t.step(none(), 0.9));
    for (int i = 0; i < 30; i++) { EXPECT_FALSE(t.step(other("Batu"), 2.0 + i * 0.1)); EXPECT_FALSE(t.step(other("Gunting"), 2.05 + i * 0.1)); }
}

TEST(HandTrigger, LowConfidenceDoesNotCount) {
    HandTrigger t;
    for (int i = 0; i < 30; i++) EXPECT_FALSE(t.step(kertas(0.6), i * 0.1));
}

TEST(HandTrigger, ABriefDropoutIsToleratedALongOneRestarts) {
    HandTrigger t;
    bool f = false;
    for (int i = 0; i < 4; i++) f |= t.step(kertas(), i * 0.1);          // 0 .. 0.3
    f |= t.step(none(), 0.4);                                            // one missing frame
    for (int i = 5; i <= 9; i++) f |= t.step(kertas(), i * 0.1);          // the hold keeps counting from 0
    EXPECT_TRUE(f);
    HandTrigger u;
    for (int i = 0; i < 4; i++) u.step(kertas(), i * 0.1);
    EXPECT_FALSE(u.step(none(), 0.9));                                   // 0.6 s without paper: restarted
    EXPECT_FALSE(u.step(kertas(), 1.0));
    EXPECT_FALSE(u.step(kertas(), 1.5));                                 // only 0.5 s since the restart
    EXPECT_TRUE(u.step(kertas(), 1.75));
}

TEST(HandTrigger, CooldownBlocksTheNextEventButNotForEver) {
    HandTrigger t;
    int fired = 0;
    for (int i = 0; i <= 50; i++) if (t.step(kertas(), i * 0.1)) fired++;   // 5 s of paper
    EXPECT_EQ(fired, 2);                                                  // at 0.7 s and again after the 3 s cooldown (about 4.0 s)
}

TEST(HandTrigger, ExpireEndsAHoldWhenReadingsStop) {
    HandTrigger t;
    t.step(kertas(), 0.0); t.step(kertas(), 0.1);
    EXPECT_TRUE(t.holding());
    t.expire(0.2);
    EXPECT_TRUE(t.holding());
    t.expire(1.0);
    EXPECT_FALSE(t.holding());
}
