#include "decode_node.hpp"

#include <exception>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    // 注意命名空间：decode_node::make_decode_node（不是 camera_frame::）
    rclcpp::spin(decode_node::make_decode_node(rclcpp::NodeOptions{}));
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("decode_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
