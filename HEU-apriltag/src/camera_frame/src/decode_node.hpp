#ifndef DECODE_NODE__DECODE_NODE_HPP_
#define DECODE_NODE__DECODE_NODE_HPP_

#include <memory>
#include <string>
#include <vector>

#include <opencv2/aruco.hpp>
#include <opencv2/aruco/charuco.hpp>
#include <opencv2/core.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker.hpp>

#include <rclcpp/rclcpp.hpp>

namespace decode_node
{

class DecodeNode : public rclcpp::Node
{
public:
  explicit DecodeNode(const rclcpp::NodeOptions & options);

private:
  void onInfo(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & msg);

  void onImage(const sensor_msgs::msg::Image::ConstSharedPtr & msg);

  void publishPose(const std_msgs::msg::Header & header,
                   const cv::Vec3d & rvec,
                   const cv::Vec3d & tvec);

  void drawCenterAxes(cv::Mat & img,
                      const cv::Vec3d & rvec,
                      const cv::Vec3d & tvec);


  bool estimatePoseMulti(const std::vector<std::vector<cv::Point2f>> & corners,
                         const std::vector<int> & ids,
                         cv::Vec3d & rvec_out,
                         cv::Vec3d & tvec_out);

  cv::Vec3d boardCenterObj() const;

  bool filterPose(cv::Vec3d & rvec, cv::Vec3d & tvec);

  cv::Ptr<cv::aruco::Dictionary> dict_from_name(const std::string & name);

  int squares_x_{6};
  int squares_y_{6};
  double square_length_{0.15};
  double marker_length_{0.12};
  int blur_ksize_{5};
  double max_pos_jump_{0.2};
  double max_angle_jump_{25.0};
  double smooth_alpha_{0.7};
  double max_reproj_error_{0.0};
  double center_off_x_{0.0};
  double center_off_y_{0.0};
  std::string board_frame_{"charuco_board"};

  cv::Mat K_;
  cv::Mat D_;
  bool has_intrinsics_{false};

  bool has_prev_pose_{false};
  cv::Vec3d prev_rvec_;
  cv::Vec3d prev_tvec_;
  size_t last_n_pts_{0};
  double last_rms_{0.0};
  int n_drop_consec_{0};
  int max_drop_frames_{3};

  cv::Ptr<cv::aruco::Dictionary> dictionary_;
  cv::Ptr<cv::aruco::DetectorParameters> params_;
  cv::Ptr<cv::aruco::CharucoBoard> board_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

std::shared_ptr<rclcpp::Node> make_decode_node(const rclcpp::NodeOptions & options);

}

#endif
