// centeringFace() against a fake `vision_face` publisher (same topics/types as src/vision_face), all in one process.
#include <gtest/gtest.h>
#include <atomic>
#include <thread>
#include "control_.hpp"

namespace {
struct FakeVisionFace {
    std::shared_ptr<rclcpp::Node> n = std::make_shared<rclcpp::Node>("fake_vision_face");
    std::shared_ptr<rclcpp::Node> spy = std::make_shared<rclcpp::Node>("spy");
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose = n->create_publisher<geometry_msgs::msg::PoseStamped>("vision_face/pose", 10);
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr err = n->create_publisher<geometry_msgs::msg::Vector3Stamped>("vision_face/error", 10);
    std::atomic<double> dist_err{0.0}, pose_x{0.01};
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr det = n->create_publisher<std_msgs::msg::Bool>("vision_face/detected", 10);
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr st = n->create_publisher<std_msgs::msg::String>("vision_face/state", 10);
    std::atomic<int> drive_msgs{0}, goal_msgs{0};
    std::atomic<int> last_pause{-1};
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr vsub = spy->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10, [this](const geometry_msgs::msg::Twist::SharedPtr m) { if (m->linear.x != 0.0 || m->angular.z != 0.0) drive_msgs++; });
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr gsub = spy->create_subscription<geometry_msgs::msg::PoseStamped>(
        "goal_pose", 10, [this](const geometry_msgs::msg::PoseStamped::SharedPtr) { goal_msgs++; });
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr psub = spy->create_subscription<std_msgs::msg::Bool>(
        "vision_face/pause", 10, [this](const std_msgs::msg::Bool::SharedPtr m) { last_pause = m->data ? 1 : 0; });
    std::atomic<bool> run{true};
    std::string state = "APPROACH";
    std::atomic<bool> detected{true};
    std::thread th;
    std::mutex mtx;

    FakeVisionFace() {
        th = std::thread([this] {
            rclcpp::executors::SingleThreadedExecutor ex;
            ex.add_node(n);
            ex.add_node(spy);
            while (run) {
                std::string s;
                { std::lock_guard<std::mutex> l(mtx); s = state; }
                geometry_msgs::msg::PoseStamped p;
                p.header.stamp = n->now();
                p.pose.orientation.w = 1.0;
                if (detected) { p.pose.position.x = pose_x; p.pose.position.y = 0.02; p.pose.position.z = 0.52; }
                pose->publish(p);
                geometry_msgs::msg::Vector3Stamped e; e.header.stamp = n->now(); e.vector.z = dist_err; err->publish(e);
                std_msgs::msg::Bool d; d.data = detected; det->publish(d);
                std_msgs::msg::String m; m.data = s; st->publish(m);
                ex.spin_some();
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
        });
    }
    ~FakeVisionFace() { run = false; th.join(); }
    void setState(const std::string &s) { std::lock_guard<std::mutex> l(mtx); state = s; }
};

void waitMatched(std::shared_ptr<RaisaController> node, FakeVisionFace &f) {
    rclcpp::Rate r(20);
    for (int i = 0; i < 60; i++) { rclcpp::spin_some(node); r.sleep(); }
    (void)f;
}
}  // namespace

class CenterTest : public ::testing::Test {
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(CenterTest, EngagesWhenVisionFaceReportsOnTargetAndNeverDrivesItself) {
    FakeVisionFace f;
    auto node = std::make_shared<RaisaController>();
    rclcpp::Rate rate(20);
    waitMatched(node, f);
    f.setState("ON_TARGET");
    FaceParams fp;
    const auto t0 = std::chrono::steady_clock::now();
    EXPECT_TRUE(centeringFace(node, rate, fp, 5.0f, 0.5f));
    EXPECT_GE(std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), 0.5);   // held for hold_time
    EXPECT_EQ(f.drive_msgs.load(), 0);
    EXPECT_EQ(f.goal_msgs.load(), 0);
    rclcpp::Rate r2(20);
    for (int i = 0; i < 10; i++) r2.sleep();
    EXPECT_EQ(f.last_pause.load(), 1);          // vision_face is paused again on exit (it must not drive during moveTo)
}

TEST_F(CenterTest, DoneNeedsTheHorizontalOffsetAndTheDistanceNotTheStateString) {
    {   // state says ON_TARGET, but the face is still 0.4 m too far: not done
        FakeVisionFace f;
        auto node = std::make_shared<RaisaController>();
        rclcpp::Rate rate(20);
        waitMatched(node, f);
        f.setState("ON_TARGET");
        f.dist_err = 0.40;
        FaceParams fp;
        EXPECT_FALSE(centeringFace(node, rate, fp, 1.2f, 0.3f));
    }
    {   // state says ON_TARGET, but the face is 20 deg to the side (x = -0.2 at z = 0.52 ... ~21 deg): not done
        FakeVisionFace f;
        auto node = std::make_shared<RaisaController>();
        rclcpp::Rate rate(20);
        waitMatched(node, f);
        f.setState("ON_TARGET");
        f.pose_x = -0.20;
        FaceParams fp;
        EXPECT_FALSE(centeringFace(node, rate, fp, 1.2f, 0.3f));
    }
    {   // state is still APPROACH but both numbers are fine: done
        FakeVisionFace f;
        auto node = std::make_shared<RaisaController>();
        rclcpp::Rate rate(20);
        waitMatched(node, f);
        f.setState("APPROACH");
        FaceParams fp;
        EXPECT_TRUE(centeringFace(node, rate, fp, 3.0f, 0.3f));
    }
}

TEST_F(CenterTest, TimesOutWhileVisionFaceIsStillApproachingAndStaysHandsOff) {
    FakeVisionFace f;
    auto node = std::make_shared<RaisaController>();
    rclcpp::Rate rate(20);
    waitMatched(node, f);
    f.setState("APPROACH");
    f.dist_err = 0.5;                            // still 0.5 m too far
    FaceParams fp;
    EXPECT_FALSE(centeringFace(node, rate, fp, 1.5f, 0.3f));
    EXPECT_EQ(f.goal_msgs.load(), 0);
    EXPECT_EQ(f.drive_msgs.load(), 0);          // only zero-velocity (stopRobot) is allowed, never a drive command
}

TEST_F(CenterTest, LostFaceDoesNotCountAsEngaged) {
    FakeVisionFace f;
    auto node = std::make_shared<RaisaController>();
    rclcpp::Rate rate(20);
    waitMatched(node, f);
    f.setState("ON_TARGET");
    f.detected = false;                          // state says ON_TARGET but the pose is all zeros: no face
    FaceParams fp;
    EXPECT_FALSE(centeringFace(node, rate, fp, 1.2f, 0.3f));
}

TEST_F(CenterTest, NoVisionFaceAtAllTimesOut) {
    auto node = std::make_shared<RaisaController>();
    rclcpp::Rate rate(20);
    FaceParams fp;
    EXPECT_FALSE(centeringFace(node, rate, fp, 1.0f, 0.3f));
}
