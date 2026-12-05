#ifndef DECODE_NODE__DECODE_NODE_HPP_
#define DECODE_NODE__DECODE_NODE_HPP_

#include <memory>

#include <rclcpp/rclcpp.hpp>

// 注意：解码节点单独用一个 C++ 命名空间 decode_node，
// 不再和采集节点（namespace camera_frame，SourceNode）混在一起。
namespace decode_node
{
std::shared_ptr<rclcpp::Node> make_decode_node(const rclcpp::NodeOptions & options);
}  // namespace decode_node

#endif  // DECODE_NODE__DECODE_NODE_HPP_
