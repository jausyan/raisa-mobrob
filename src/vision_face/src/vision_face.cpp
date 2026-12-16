#include "vision_face_.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<VisionFaceNode>();
  rclcpp::spin(node);
  node.reset();            // destructor stops the robot (zero velocity) and closes stream / recorder
  rclcpp::shutdown();
  return 0;
}
