// Makes the simulated "person" walk back and forth across the room.
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>

class PersonWalker : public rclcpp::Node {
public:
  PersonWalker() : Node("person_walker") {
    speed_ = declare_parameter("speed", 0.4);
    half_period_ = declare_parameter("half_period", 8.0);  // s per direction
    pub_ = create_publisher<geometry_msgs::msg::Twist>("/person/cmd_vel", 10);
    t0_ = now();
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] {
      double t = (now() - t0_).seconds();
      int phase = static_cast<int>(t / half_period_) % 2;
      geometry_msgs::msg::Twist c;
      c.linear.y = phase == 0 ? -speed_ : speed_;   // walks along world Y
      pub_->publish(c);
    });
  }
private:
  double speed_, half_period_;
  rclcpp::Time t0_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PersonWalker>());
}
