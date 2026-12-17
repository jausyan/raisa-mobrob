#include <gtest/gtest.h>
#include "vision_order_.hpp"

static VisionOrder o(const char *s) { return parseVisionOrder(s); }

TEST(VisionOrder, ModeOrdersInVisionGeoStyle) {
    EXPECT_EQ(o("RAISA-GO:VISION-FACE").kind, VisionOrder::Kind::SET);
    EXPECT_EQ(o("RAISA-GO:VISION-FACE").mode, VisionMode::FACE);
    EXPECT_EQ(o("RAISA-GO:VISION-HAND").mode, VisionMode::HAND);
    EXPECT_EQ(o("RAISA-GO:VISION-PAUSE").mode, VisionMode::PAUSE);
    EXPECT_EQ(o("MISSION-DONE").mode, VisionMode::PAUSE);
    EXPECT_EQ(o("mission-done now").kind, VisionOrder::Kind::SET);   // starts-with match, like vision_geo
}

TEST(VisionOrder, CaseAndWhitespaceDoNotMatter) {
    EXPECT_EQ(o("  raisa-go:vision-hand \n").mode, VisionMode::HAND);
    EXPECT_EQ(o("Raisa-Go:Vision-Pause").mode, VisionMode::PAUSE);
}

TEST(VisionOrder, ShortAliases) {
    EXPECT_EQ(o("VISION:FACE").mode, VisionMode::FACE);
    EXPECT_EQ(o("vision:hand").mode, VisionMode::HAND);
    EXPECT_EQ(o("VISION:PAUSE").mode, VisionMode::PAUSE);
}

TEST(VisionOrder, PlainGoIsAStartOrder) {
    EXPECT_EQ(o("RAISA-GO").kind, VisionOrder::Kind::START);
    EXPECT_EQ(o("RAISA-GO:SOMETHING").kind, VisionOrder::Kind::START);
}

TEST(VisionOrder, NotOrders) {
    EXPECT_EQ(o("").kind, VisionOrder::Kind::NONE);
    EXPECT_EQ(o("hello").kind, VisionOrder::Kind::NONE);
    EXPECT_EQ(o("ACK:RAISA-GO:VISION-FACE").kind, VisionOrder::Kind::NONE);   // confirmations are not orders
    EXPECT_EQ(o("RAISA-GO:VISION-BANANA").kind, VisionOrder::Kind::NONE);     // unknown mode: refused, nothing changes
    EXPECT_EQ(o("UAV-GO:VISION-PAUSE").kind, VisionOrder::Kind::NONE);        // the drone's orders are not ours
}
