#include "LIVMapper.h"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("laserMapping", options);
  LIVMapper mapper(node);
  mapper.initializeSubscribersAndPublishers();
  mapper.run();
  if (rclcpp::ok()) rclcpp::shutdown();
  return 0;
}
