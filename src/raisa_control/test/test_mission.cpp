#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include "mission_.hpp"

static const char *kDelivery = R"({"type":"delivery","sender":{"name":"A","x":1.0,"y":2.0,"yaw":0.5},"receiver":{"name":"B","x":-3.0,"y":4.0,"yaw":3.1}})";

TEST(MissionCommand, DeliveryParses) {
    MissionCommand c; std::string err;
    ASSERT_TRUE(parseMissionCommand(kDelivery, c, err)) << err;
    EXPECT_EQ(c.type, "delivery");
    EXPECT_EQ(c.sender.name, "A"); EXPECT_DOUBLE_EQ(c.sender.x, 1.0); EXPECT_DOUBLE_EQ(c.sender.yaw, 0.5);
    EXPECT_EQ(c.receiver.name, "B"); EXPECT_DOUBLE_EQ(c.receiver.y, 4.0);
    EXPECT_FALSE(c.has_home);
}

TEST(MissionCommand, GuideAndOptionalHome) {
    MissionCommand c; std::string err;
    ASSERT_TRUE(parseMissionCommand(R"({"type":"guide","dest":{"name":"Lab","x":1,"y":2,"yaw":0},"home":{"name":"home","x":0,"y":0,"yaw":0}})", c, err)) << err;
    EXPECT_EQ(c.type, "guide"); EXPECT_EQ(c.dest.name, "Lab"); EXPECT_TRUE(c.has_home); EXPECT_EQ(c.home.name, "home");
    ASSERT_TRUE(parseMissionCommand(R"({"type":"guide","dest":{"name":"Lab","x":1,"y":2,"yaw":0},"home":null})", c, err));
    EXPECT_FALSE(c.has_home);
}

TEST(MissionCommand, RefusesAnythingMalformed) {
    MissionCommand c; std::string err;
    EXPECT_FALSE(parseMissionCommand("not json", c, err));
    EXPECT_FALSE(parseMissionCommand("[1,2]", c, err));
    EXPECT_FALSE(parseMissionCommand(R"({"type":"fly"})", c, err));
    EXPECT_FALSE(parseMissionCommand(R"({"type":"delivery","sender":{"name":"A","x":1,"y":2,"yaw":0}})", c, err));              // no receiver
    EXPECT_FALSE(parseMissionCommand(R"({"type":"guide","dest":{"name":"","x":1,"y":2,"yaw":0}})", c, err));                   // empty name
    EXPECT_FALSE(parseMissionCommand(R"({"type":"guide","dest":{"name":"L","x":"1","y":2,"yaw":0}})", c, err));                // string, not a number
    EXPECT_FALSE(parseMissionCommand(R"({"type":"guide","dest":{"name":"L","x":99999,"y":2,"yaw":0}})", c, err));              // absurd
    EXPECT_FALSE(parseMissionCommand(R"({"type":"guide","dest":{"name":"L","x":1,"y":2}})", c, err));                          // no yaw
    EXPECT_FALSE(parseMissionCommand(std::string(R"({"type":"guide","dest":{"name":")") + std::string(41, 'a') + R"(","x":1,"y":2,"yaw":0}})", c, err));
    EXPECT_FALSE(err.empty());
}

TEST(MissionUi, JsonShape) {
    UiState s;
    s.mission = "delivery"; s.stage = "AT_SENDER"; s.text = "Tekan KIRIM"; s.detail = "A"; s.step = 2; s.steps = 4; s.timeout_left = 10.5;
    s.buttons = {{"sent", "KIRIM", false}, {"cancel", "BATAL", true}};
    const auto j = nlohmann::json::parse(uiToJson(s));
    EXPECT_EQ(j["stage"], "AT_SENDER");
    ASSERT_EQ(j["buttons"].size(), 2u);
    EXPECT_EQ(j["buttons"][0]["id"], "sent");
    EXPECT_TRUE(j["buttons"][1]["danger"].get<bool>());
    EXPECT_DOUBLE_EQ(j["timeout_left"].get<double>(), 10.5);
}

TEST(Mission, ParsesAHelpCommand) {
    MissionCommand c; std::string err;
    ASSERT_TRUE(parseMissionCommand(R"({"type":"help","waypoints":[{"name":"A","x":1,"y":2,"yaw":0},{"name":"B","x":3,"y":4,"yaw":1}],"home":{"name":"H","x":0,"y":0,"yaw":0}})", c, err)) << err;
    EXPECT_EQ(c.type, "help");
    ASSERT_EQ(c.waypoints.size(), 2u);
    EXPECT_EQ(c.waypoints[1].name, "B");
    EXPECT_TRUE(c.has_home);
}

TEST(Mission, RefusesBadHelpCommands) {
    MissionCommand c; std::string err;
    EXPECT_FALSE(parseMissionCommand(R"({"type":"help"})", c, err));
    EXPECT_FALSE(parseMissionCommand(R"({"type":"help","waypoints":[]})", c, err));
    EXPECT_FALSE(parseMissionCommand(R"({"type":"help","waypoints":[{"name":"A","x":1,"y":2}]})", c, err));      // no yaw
    EXPECT_FALSE(parseMissionCommand(R"({"type":"help","waypoints":"x"})", c, err));
    std::string many = R"({"type":"help","waypoints":[)";
    for (int i = 0; i < 13; i++) many += std::string(i ? "," : "") + R"({"name":"W","x":1,"y":2,"yaw":0})";
    EXPECT_FALSE(parseMissionCommand(many + "]}", c, err));                                                       // more than 12
}
