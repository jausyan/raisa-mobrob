// delivery / guide sequences against a fake reeman_bridge and a fake kiosk (buttons), one process, no robot.
#include <gtest/gtest.h>
#include <atomic>
#include <mutex>
#include <thread>
#include <nlohmann/json.hpp>
#include "missions_.hpp"

namespace {
struct Fake {
    std::shared_ptr<rclcpp::Node> n = std::make_shared<rclcpp::Node>("fake_bridge_and_kiosk");
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose = n->create_publisher<geometry_msgs::msg::PoseStamped>("reeman/pose", 10);
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr nav = n->create_publisher<std_msgs::msg::String>("reeman/nav_status", 10);
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr gstat = n->create_publisher<std_msgs::msg::String>("reeman/goal_status", 10);
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr button = n->create_publisher<std_msgs::msg::String>("mission/button", 10);
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr stop = n->create_publisher<std_msgs::msg::Empty>("mission/stop", 10);
    std::mutex mx;
    std::vector<std::string> stages;               // every new stage seen on mission/ui
    std::vector<std::pair<double, double>> goals;  // goal_pose x, y
    std::string stage;
    std::map<std::string, std::string> auto_press; // stage -> button the fake visitor presses once the stage is shown
    double x = 0, y = 0, goal_x = 0, goal_y = 0;
    double t_goal = -1, goal_delay = 1.0;
    std::atomic<bool> run{true};
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr gsub = n->create_subscription<geometry_msgs::msg::PoseStamped>(
        "goal_pose", 10, [this](const geometry_msgs::msg::PoseStamped::SharedPtr m) {
            std::lock_guard<std::mutex> l(mx);
            goals.push_back({m->pose.position.x, m->pose.position.y});
            goal_x = m->pose.position.x; goal_y = m->pose.position.y; t_goal = n->now().seconds();
            std_msgs::msg::String s; s.data = "sent"; gstat->publish(s);
        });
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr csub = n->create_subscription<std_msgs::msg::Empty>(
        "cancel", 10, [this](const std_msgs::msg::Empty::SharedPtr) { std::lock_guard<std::mutex> l(mx); t_goal = -1; });
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr usub = n->create_subscription<std_msgs::msg::String>(
        "mission/ui", 10, [this](const std_msgs::msg::String::SharedPtr m) {
            const auto j = nlohmann::json::parse(m->data, nullptr, false);
            if (j.is_discarded()) return;
            const std::string st = j.value("stage", "");
            std::lock_guard<std::mutex> l(mx);
            if (st != stage) {
                stage = st;
                stages.push_back(st);
                auto it = auto_press.find(st);
                if (it != auto_press.end()) { std_msgs::msg::String b; b.data = it->second; button->publish(b); }
            }
        });
    std::thread th;
    Fake() {
        th = std::thread([this] {
            rclcpp::executors::SingleThreadedExecutor ex;
            ex.add_node(n);
            while (run) {
                {
                    std::lock_guard<std::mutex> l(mx);
                    const double t = n->now().seconds();
                    std_msgs::msg::String ns;
                    if (t_goal > 0 && t - t_goal < goal_delay) { ns.data = R"({"res":1,"reason":0,"dist":2.0})"; }
                    else if (t_goal > 0) { x = goal_x; y = goal_y; ns.data = R"({"res":3,"reason":0,"dist":0.0})"; }
                    else ns.data = R"({"res":6,"reason":0,"dist":0.0})";
                    nav->publish(ns);
                }
                geometry_msgs::msg::PoseStamped p;
                p.header.stamp = n->now(); p.pose.position.x = x; p.pose.position.y = y; p.pose.orientation.w = 1.0;
                pose->publish(p);
                ex.spin_some();
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
        });
    }
    ~Fake() { run = false; th.join(); }
    bool sawInOrder(const std::vector<std::string> &want) {
        std::lock_guard<std::mutex> l(mx);
        size_t i = 0;
        for (const auto &s : stages) if (i < want.size() && s == want[i]) ++i;
        return i == want.size();
    }
    bool saw(const std::string &st) { std::lock_guard<std::mutex> l(mx); for (const auto &s : stages) if (s == st) return true; return false; }
    size_t goalCount() { std::lock_guard<std::mutex> l(mx); return goals.size(); }
};


// minimal stand-in for src/vision_face (same topics/types): state, pose, error, detected; records vision_face/pause
struct FakeVf {
    std::shared_ptr<rclcpp::Node> n = std::make_shared<rclcpp::Node>("fake_vision_face_m");
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose = n->create_publisher<geometry_msgs::msg::PoseStamped>("vision_face/pose", 10);
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr err = n->create_publisher<geometry_msgs::msg::Vector3Stamped>("vision_face/error", 10);
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr det = n->create_publisher<std_msgs::msg::Bool>("vision_face/detected", 10);
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr st = n->create_publisher<std_msgs::msg::String>("vision_face/state", 10);
    std::atomic<int> last_pause{-1}, unpaused{0}, goals_unpaused{0};
    std::atomic<int> mode{1};                               // vision_order_.hpp: 0 PAUSE, 1 FACE, 2 HAND (set by /vision/order, like the real node)
    std::mutex omx;
    std::vector<std::string> orders;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr trig = n->create_publisher<std_msgs::msg::String>("vision_face/trigger", 10);
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr osub = n->create_subscription<std_msgs::msg::String>(
        "/vision/order", 10, [this](const std_msgs::msg::String::SharedPtr m) {
            std::lock_guard<std::mutex> l(omx);
            orders.push_back(m->data);
            const std::string &d = m->data;                         // the order format of vision_face (vision_order_.hpp), the three we use
            if (d == "RAISA-GO:VISION-PAUSE") mode = 0; else if (d == "RAISA-GO:VISION-HAND") mode = 2; else if (d == "RAISA-GO:VISION-FACE") mode = 1;
        });
    void fire() { std_msgs::msg::String t; t.data = "HAND:Kertas"; trig->publish(t); if (mode == 2) mode = 1; }   // the real node turns itself to FACE
    bool sawOrder(const std::string &o) { std::lock_guard<std::mutex> l(omx); for (auto &x : orders) if (x == o) return true; return false; }
    std::atomic<bool> paused{false};                        // like the real node: it starts un-paused and drives whenever it is not paused
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr psub = n->create_subscription<std_msgs::msg::Bool>(
        "vision_face/pause", 10, [this](const std_msgs::msg::Bool::SharedPtr m) { last_pause = m->data ? 1 : 0; paused = m->data; if (!m->data) unpaused++; });
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr gsub = n->create_subscription<geometry_msgs::msg::PoseStamped>(
        "goal_pose", 10, [this](const geometry_msgs::msg::PoseStamped::SharedPtr) { if (!paused) goals_unpaused++; });
    std::atomic<bool> run{true}, face;
    std::string state;
    std::thread th;
    FakeVf(bool with_face, const std::string &state_) : face(with_face), state(state_) {
        th = std::thread([this] {
            rclcpp::executors::SingleThreadedExecutor ex;
            ex.add_node(n);
            while (run) {
                geometry_msgs::msg::PoseStamped p; p.header.stamp = n->now(); p.pose.orientation.w = 1.0;
                if (face) { p.pose.position.x = 0.01; p.pose.position.y = 0.02; p.pose.position.z = 0.52; }
                pose->publish(p);
                geometry_msgs::msg::Vector3Stamped e; e.header.stamp = n->now(); err->publish(e);
                std_msgs::msg::Bool d; d.data = face; det->publish(d);
                std_msgs::msg::String m; m.data = (paused || mode == 0) ? "PAUSED" : mode == 2 ? "HAND_WAIT" : state; st->publish(m);
                ex.spin_some();
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
        });
    }
    ~FakeVf() { run = false; th.join(); }
};

void settle(const std::shared_ptr<RaisaController> &node) {
    rclcpp::Rate r(20);
    for (int i = 0; i < 40; i++) { rclcpp::spin_some(node); r.sleep(); }
}

MissionCommand delivery(bool home = false) {
    MissionCommand c; std::string err;
    EXPECT_TRUE(parseMissionCommand(std::string(R"({"type":"delivery","sender":{"name":"A","x":5,"y":1,"yaw":0},"receiver":{"name":"B","x":-4,"y":2,"yaw":1.5})") .substr(0, 0) +
        (home ? R"({"type":"delivery","sender":{"name":"A","x":5,"y":1,"yaw":0},"receiver":{"name":"B","x":-4,"y":2,"yaw":1.5},"home":{"name":"H","x":0,"y":0,"yaw":0}})"
              : R"({"type":"delivery","sender":{"name":"A","x":5,"y":1,"yaw":0},"receiver":{"name":"B","x":-4,"y":2,"yaw":1.5}})"), c, err)) << err;
    return c;
}
}  // namespace

class MissionsTest : public ::testing::Test {
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(MissionsTest, DeliveryGoesSenderWaitsForKirimGoesReceiverWaitsForSelesai) {
    Fake f;
    f.auto_press = {{"AT_SENDER", "sent"}, {"AT_RECEIVER", "received"}};
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    InteractiveParams p;
    p.wait_sender_s = 10; p.wait_receiver_s = 10;
    EXPECT_EQ(runDelivery(node, rate, ui, delivery(), p), MissionResult::DONE);
    EXPECT_TRUE(f.sawInOrder({"GO_SENDER", "AT_SENDER", "GO_RECEIVER", "AT_RECEIVER"}));
    ASSERT_EQ(f.goalCount(), 2u);
    EXPECT_EQ(f.goals[0].first, 5.0);                       // sender first, then receiver
    EXPECT_EQ(f.goals[1].first, -4.0);
}

TEST_F(MissionsTest, DeliveryNeverLeavesTheSenderWithoutTheButton) {
    Fake f;                                                 // nobody presses anything
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    InteractiveParams p;
    p.wait_sender_s = 2.0;
    EXPECT_EQ(runDelivery(node, rate, ui, delivery(), p), MissionResult::CANCELLED);
    EXPECT_TRUE(f.saw("AT_SENDER"));
    EXPECT_FALSE(f.saw("GO_RECEIVER"));
    EXPECT_EQ(f.goalCount(), 1u);                           // only the trip to the sender
}

TEST_F(MissionsTest, CancelButtonAtTheSenderEndsTheMission) {
    Fake f;
    f.auto_press = {{"AT_SENDER", "cancel"}};
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    InteractiveParams p;
    EXPECT_EQ(runDelivery(node, rate, ui, delivery(), p), MissionResult::CANCELLED);
    EXPECT_FALSE(f.saw("GO_RECEIVER"));
}

TEST_F(MissionsTest, WrongButtonsAreIgnored) {
    Fake f;
    f.auto_press = {{"AT_SENDER", "received"}};             // the receiver's button at the sender's screen: nothing happens
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    InteractiveParams p;
    p.wait_sender_s = 2.0;
    EXPECT_EQ(runDelivery(node, rate, ui, delivery(), p), MissionResult::CANCELLED);   // timed out, not advanced
    EXPECT_FALSE(f.saw("GO_RECEIVER"));
}

TEST_F(MissionsTest, DeliveryReturnsHomeWhenAsked) {
    Fake f;
    f.auto_press = {{"AT_SENDER", "sent"}, {"AT_RECEIVER", "received"}};
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    InteractiveParams p;
    EXPECT_EQ(runDelivery(node, rate, ui, delivery(true), p), MissionResult::DONE);
    EXPECT_TRUE(f.sawInOrder({"GO_SENDER", "AT_SENDER", "GO_RECEIVER", "AT_RECEIVER", "GO_HOME"}));
    EXPECT_EQ(f.goalCount(), 3u);
}

TEST_F(MissionsTest, GuideWaitsForMulaiThenGoesAndAnnouncesArrival) {
    Fake f;
    f.auto_press = {{"READY", "start"}};
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    InteractiveParams p;
    p.arrived_hold_s = 1.0;
    MissionCommand c; std::string err;
    ASSERT_TRUE(parseMissionCommand(R"({"type":"guide","dest":{"name":"Lab","x":3,"y":3,"yaw":0}})", c, err));
    EXPECT_EQ(runGuide(node, rate, ui, c, p), MissionResult::DONE);
    EXPECT_TRUE(f.sawInOrder({"READY", "GO", "ARRIVED"}));
    EXPECT_EQ(f.goalCount(), 1u);
}

TEST_F(MissionsTest, GuideDoesNotMoveIfNobodyPressesMulai) {
    Fake f;
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    InteractiveParams p;
    p.wait_start_s = 1.5;
    MissionCommand c; std::string err;
    ASSERT_TRUE(parseMissionCommand(R"({"type":"guide","dest":{"name":"Lab","x":3,"y":3,"yaw":0}})", c, err));
    EXPECT_EQ(runGuide(node, rate, ui, c, p), MissionResult::CANCELLED);
    EXPECT_EQ(f.goalCount(), 0u);
}

TEST_F(MissionsTest, StopRequestCancelsWhileDriving) {
    Fake f;
    f.goal_delay = 30.0;                                    // the base never arrives
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    InteractiveParams p;
    std::thread t([&] { std::this_thread::sleep_for(std::chrono::seconds(2)); f.stop->publish(std_msgs::msg::Empty()); });
    EXPECT_EQ(runDelivery(node, rate, ui, delivery(), p), MissionResult::CANCELLED);
    t.join();
    EXPECT_FALSE(f.saw("AT_SENDER"));
}

TEST_F(MissionsTest, DeliveryApproachesThePersonWithVisionFaceAtSenderAndReceiver) {
    Fake f;
    FakeVf vf(true, "ON_TARGET");                           // a face is centred and at its distance
    f.auto_press = {{"AT_SENDER", "sent"}, {"AT_RECEIVER", "received"}};
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    InteractiveParams p;
    p.approach_person = true;
    p.approach_hold_s = 0.3;
    EXPECT_EQ(runDelivery(node, rate, ui, delivery(), p), MissionResult::DONE);
    EXPECT_TRUE(f.sawInOrder({"GO_SENDER", "APPROACH", "AT_SENDER", "GO_RECEIVER", "APPROACH", "AT_RECEIVER"}));
    settle(node);
    EXPECT_GE(vf.unpaused.load(), 2);                       // vision_face was woken up for each approach
    settle(node);                                           // let the fake receive the last messages
    EXPECT_EQ(vf.last_pause.load(), 1);                     // and paused again, it must not drive during moveTo
    EXPECT_EQ(f.goalCount(), 2u);                           // the approach drives through vision_face, not through nav goals
    EXPECT_EQ(vf.goals_unpaused.load(), 0);                 // vision_face was paused (state PAUSED) every time a waypoint goal was sent
}

TEST_F(MissionsTest, VisionFaceIsPausedBeforeEveryGoalEvenWithoutTheApproach) {
    Fake f;
    FakeVf vf(true, "APPROACH");                            // started un-paused, would drive towards the face and fight the navigation
    f.auto_press = {{"AT_SENDER", "sent"}, {"AT_RECEIVER", "received"}};
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    InteractiveParams p;                                    // approach_person = false
    EXPECT_FALSE(vf.paused.load());
    EXPECT_EQ(runDelivery(node, rate, ui, delivery(), p), MissionResult::DONE);
    EXPECT_EQ(f.goalCount(), 2u);
    EXPECT_EQ(vf.goals_unpaused.load(), 0);
    EXPECT_TRUE(vf.paused.load());
    EXPECT_EQ(vf.unpaused.load(), 0);                       // and it was never un-paused
}

TEST_F(MissionsTest, ApproachIsSkippedWhenVisionFaceIsNotRunning) {
    Fake f;                                                 // no vision_face at all
    f.auto_press = {{"AT_SENDER", "sent"}, {"AT_RECEIVER", "received"}};
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    InteractiveParams p;
    p.approach_person = true;
    p.approach_wait_vf_s = 0.5;
    EXPECT_EQ(runDelivery(node, rate, ui, delivery(), p), MissionResult::DONE);
    EXPECT_FALSE(f.saw("APPROACH"));
}

TEST_F(MissionsTest, NoFaceAtTheSenderDoesNotBlockTheDelivery) {
    Fake f;
    FakeVf vf(false, "SEARCH");                             // vision_face runs but nobody stands there
    f.auto_press = {{"AT_SENDER", "sent"}, {"AT_RECEIVER", "received"}};
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    InteractiveParams p;
    p.approach_person = true;
    p.approach_timeout_s = 1.5;
    EXPECT_EQ(runDelivery(node, rate, ui, delivery(), p), MissionResult::DONE);
    EXPECT_TRUE(f.sawInOrder({"APPROACH", "AT_SENDER", "GO_RECEIVER", "APPROACH", "AT_RECEIVER"}));
    settle(node);                                           // let the fake receive the last messages
    EXPECT_EQ(vf.last_pause.load(), 1);
}

TEST_F(MissionsTest, StopRequestDuringTheApproachCancels) {
    Fake f;
    FakeVf vf(false, "SEARCH");
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    InteractiveParams p;
    p.approach_person = true;
    p.approach_timeout_s = 20.0;
    std::thread stopper([&] { while (!f.saw("APPROACH")) std::this_thread::sleep_for(std::chrono::milliseconds(50)); f.stop->publish(std_msgs::msg::Empty()); });
    EXPECT_EQ(runDelivery(node, rate, ui, delivery(), p), MissionResult::CANCELLED);
    stopper.join();
    EXPECT_FALSE(f.saw("AT_SENDER"));
    settle(node);                                           // let the fake receive the last messages
    EXPECT_EQ(vf.last_pause.load(), 1);
}

namespace {
MissionCommand helpCmd(bool home = false) {
    MissionCommand c; std::string err;
    EXPECT_TRUE(parseMissionCommand(home ? R"({"type":"help","waypoints":[{"name":"A","x":5,"y":1,"yaw":0},{"name":"B","x":-4,"y":2,"yaw":1.5},{"name":"C","x":2,"y":-3,"yaw":0}],"home":{"name":"H","x":0,"y":0,"yaw":0}})"
                                     : R"({"type":"help","waypoints":[{"name":"A","x":5,"y":1,"yaw":0},{"name":"B","x":-4,"y":2,"yaw":1.5},{"name":"C","x":2,"y":-3,"yaw":0}]})", c, err)) << err;
    return c;
}
InteractiveParams helpParams() {
    InteractiveParams p;
    p.approach_hold_s = 0.3; p.help_wait_s = 15; p.help_menu_s = 10; p.wait_sender_s = 10; p.wait_receiver_s = 10; p.arrived_hold_s = 0.5;
    return p;
}
}  // namespace

TEST_F(MissionsTest, HelpWaitsForARaisedHandThenAlignsThenOffersTheMenuAndDelivers) {
    Fake f;
    FakeVf vf(true, "ON_TARGET");
    f.auto_press = {{"MENU", "mode:delivery"}, {"PICK_SENDER", "wp:0"}, {"PICK_RECEIVER", "wp:1"}, {"AT_SENDER", "sent"}, {"AT_RECEIVER", "received"}};
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    std::thread hand([&] { while (!f.saw("SEARCH_HELP")) std::this_thread::sleep_for(std::chrono::milliseconds(50)); std::this_thread::sleep_for(std::chrono::milliseconds(800)); vf.fire(); });
    EXPECT_EQ(runHelp(node, rate, ui, helpCmd(), helpParams()), MissionResult::DONE);
    hand.join();
    EXPECT_TRUE(f.sawInOrder({"SEARCH_HELP", "APPROACH", "MENU", "PICK_SENDER", "PICK_RECEIVER", "GO_SENDER", "AT_SENDER", "GO_RECEIVER", "AT_RECEIVER"}));
    EXPECT_TRUE(vf.sawOrder("RAISA-GO:VISION-HAND"));       // looked for the raised hand first
    EXPECT_TRUE(vf.sawOrder("RAISA-GO:VISION-FACE"));       // then for the face
    EXPECT_TRUE(vf.sawOrder("RAISA-GO:VISION-PAUSE"));      // and paused for the navigation
    ASSERT_EQ(f.goalCount(), 2u);
    EXPECT_EQ(f.goals[0].first, 5.0);                       // the sender picked on the kiosk, then the receiver
    EXPECT_EQ(f.goals[1].first, -4.0);
    EXPECT_EQ(vf.goals_unpaused.load(), 0);                 // no goal was sent while the vision was running
}

TEST_F(MissionsTest, HelpGuideGoesToThePickedWaypointWithoutAskingMulaiAgain) {
    Fake f;
    FakeVf vf(true, "ON_TARGET");
    f.auto_press = {{"MENU", "mode:guide"}, {"PICK_DEST", "wp:2"}};
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    std::thread hand([&] { while (!f.saw("SEARCH_HELP")) std::this_thread::sleep_for(std::chrono::milliseconds(50)); vf.fire(); });
    EXPECT_EQ(runHelp(node, rate, ui, helpCmd(), helpParams()), MissionResult::DONE);
    hand.join();
    EXPECT_TRUE(f.sawInOrder({"SEARCH_HELP", "MENU", "PICK_DEST", "GO", "ARRIVED"}));
    EXPECT_FALSE(f.saw("READY"));
    ASSERT_EQ(f.goalCount(), 1u);
    EXPECT_EQ(f.goals[0].first, 2.0);
    EXPECT_EQ(vf.goals_unpaused.load(), 0);
}

TEST_F(MissionsTest, HelpNeverMovesWithoutARaisedHand) {
    Fake f;
    FakeVf vf(false, "SEARCH");
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    InteractiveParams p = helpParams();
    p.help_wait_s = 1.5;
    EXPECT_EQ(runHelp(node, rate, ui, helpCmd(), p), MissionResult::CANCELLED);
    EXPECT_TRUE(f.saw("SEARCH_HELP"));
    EXPECT_FALSE(f.saw("MENU"));
    EXPECT_EQ(f.goalCount(), 0u);
}

TEST_F(MissionsTest, HelpTriggerFromTheWrongTimeIsNotRemembered) {
    Fake f;
    FakeVf vf(false, "SEARCH");
    vf.fire();                                              // an old trigger from before the mission
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    InteractiveParams p = helpParams();
    p.help_wait_s = 1.5;
    EXPECT_EQ(runHelp(node, rate, ui, helpCmd(), p), MissionResult::CANCELLED);
    EXPECT_FALSE(f.saw("MENU"));
}

TEST_F(MissionsTest, HelpCancelWhileWaitingStopsAndPausesTheVision) {
    Fake f;
    FakeVf vf(false, "SEARCH");
    f.auto_press = {{"SEARCH_HELP", "cancel"}};
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    EXPECT_EQ(runHelp(node, rate, ui, helpCmd(), helpParams()), MissionResult::CANCELLED);
    settle(node);
    EXPECT_EQ(vf.mode.load(), 0);                           // paused: it does not keep looking
    EXPECT_EQ(f.goalCount(), 0u);
}

TEST_F(MissionsTest, HelpFailsAtOnceWhenVisionFaceIsNotRunning) {
    Fake f;                                                 // no vision_face
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    InteractiveParams p = helpParams();
    p.approach_wait_vf_s = 0.5;
    EXPECT_EQ(runHelp(node, rate, ui, helpCmd(), p), MissionResult::FAILED);
    EXPECT_FALSE(f.saw("SEARCH_HELP"));
}

TEST_F(MissionsTest, HelpMenuOffersNoDeliveryWithASingleWaypoint) {
    Fake f;
    FakeVf vf(true, "ON_TARGET");
    f.auto_press = {{"MENU", "mode:delivery"}};             // not offered, so the press is ignored and the menu times out
    auto node = std::make_shared<RaisaController>();
    settle(node);
    rclcpp::Rate rate(20);
    UiPublisher ui(node);
    MissionCommand c; std::string err;
    ASSERT_TRUE(parseMissionCommand(R"({"type":"help","waypoints":[{"name":"A","x":5,"y":1,"yaw":0}]})", c, err));
    InteractiveParams p = helpParams();
    p.help_menu_s = 1.5;
    std::thread hand([&] { while (!f.saw("SEARCH_HELP")) std::this_thread::sleep_for(std::chrono::milliseconds(50)); vf.fire(); });
    EXPECT_EQ(runHelp(node, rate, ui, c, p), MissionResult::CANCELLED);
    hand.join();
    EXPECT_TRUE(f.saw("MENU"));
    EXPECT_FALSE(f.saw("PICK_SENDER"));
    EXPECT_EQ(f.goalCount(), 0u);
}
