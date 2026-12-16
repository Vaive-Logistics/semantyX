// Standalone executable; the node is also a component:
// semantic_inference_ros::SegmentatorNode (load it in the camera driver's
// container for intra-process image transport).
#include "semantic_inference_ros/segmentator_node.hpp"

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  std::vector<std::string> args(argv + 1, argv + argc);
  rclcpp::NodeOptions options;
  options.arguments(args);
  auto seg = std::make_shared<semantic_inference_ros::SegmentatorNode>(options);
  rclcpp::spin(seg);
  rclcpp::shutdown();
  return 0;
}
