#include "decode_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/aruco.hpp>
#include <opencv2/aruco/charuco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker.hpp>

namespace decode_node
{

namespace
{

void quatFromMat(const cv::Mat & R, tf2::Quaternion & q)
{
  tf2::Matrix3x3 m(R.at<double>(0, 0), R.at<double>(0, 1), R.at<double>(0, 2),
                   R.at<double>(1, 0), R.at<double>(1, 1), R.at<double>(1, 2),
                   R.at<double>(2, 0), R.at<double>(2, 1), R.at<double>(2, 2));
  m.getRotation(q);
  q.normalize();
}

cv::Vec3d mat3mul(const cv::Mat & R, const cv::Vec3d & v)
{
  return cv::Vec3d(
    R.at<double>(0, 0) * v[0] + R.at<double>(0, 1) * v[1] + R.at<double>(0, 2) * v[2],
    R.at<double>(1, 0) * v[0] + R.at<double>(1, 1) * v[1] + R.at<double>(1, 2) * v[2],
    R.at<double>(2, 0) * v[0] + R.at<double>(2, 1) * v[1] + R.at<double>(2, 2) * v[2]);
}

void drawMarkerIds(cv::Mat & img,
                   const std::vector<std::vector<cv::Point2f>> & corners,
                   const std::vector<int> & ids)
{
  for (size_t i = 0; i < corners.size() && i < ids.size(); ++i) {
    const auto & c = corners[i];
    for (int j = 0; j < 4; ++j) {
      cv::line(img, c[j], c[(j + 1) % 4], cv::Scalar(178, 102, 255), 2, cv::LINE_AA);
    }

    cv::Point2f anchor = c[0];
    for (int j = 1; j < 4; ++j) {
      if (c[j].x + c[j].y < anchor.x + anchor.y) {
        anchor = c[j];
      }
    }
    anchor.y -= 6.0f;

    const std::string txt = std::to_string(ids[i]);
    cv::putText(img, txt, anchor, cv::FONT_HERSHEY_SIMPLEX, 0.7,
                cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
    cv::putText(img, txt, anchor, cv::FONT_HERSHEY_SIMPLEX, 0.7,
                cv::Scalar(255, 255, 255), 1, cv::LINE_AA);

    for (int j = 0; j < 4; ++j) {
      cv::circle(img, c[j], 4, cv::Scalar(0, 0, 0), -1, cv::LINE_AA);
      cv::circle(img, c[j], 3, cv::Scalar(0, 0, 255), -1, cv::LINE_AA);
    }
  }
}

}

DecodeNode::DecodeNode(const rclcpp::NodeOptions & options)
: Node("decode_node", options)
{
  squares_x_     = declare_parameter<int>("squares_x", 6);
  squares_y_     = declare_parameter<int>("squares_y", 6);
  square_length_ = declare_parameter<double>("square_length", 0.15);
  marker_length_ = declare_parameter<double>("marker_length", 0.12);
  board_frame_   = declare_parameter<std::string>("board_frame", "charuco_board");

  blur_ksize_    = declare_parameter<int>("blur_ksize", 5);

  max_pos_jump_    = declare_parameter<double>("max_pos_jump", 0.2);
  max_angle_jump_  = declare_parameter<double>("max_angle_jump", 25.0);
  smooth_alpha_    = declare_parameter<double>("smooth_alpha", 0.7);
  max_reproj_error_ = declare_parameter<double>("max_reproj_error", 0.0);
  max_drop_frames_ = static_cast<int>(declare_parameter<int>("max_drop_frames", 3));

  center_off_x_    = declare_parameter<double>("center_offset_x", 0.0);
  center_off_y_    = declare_parameter<double>("center_offset_y", 0.0);

  const auto dict_name   = declare_parameter<std::string>("dictionary", "DICT_4X4_50");
  const auto image_topic = declare_parameter<std::string>("image_topic", "/camera/front/capture");
  const auto info_topic  = declare_parameter<std::string>("info_topic", "/camera/front/camera_info");

  dictionary_ = dict_from_name(dict_name);
  params_     = cv::aruco::DetectorParameters::create();

  params_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;

  board_ = cv::aruco::CharucoBoard::create(
    squares_x_, squares_y_,
    static_cast<float>(square_length_),
    static_cast<float>(marker_length_),
    dictionary_);

  const auto sensor_qos = rclcpp::SensorDataQoS();

  image_sub_ = create_subscription<sensor_msgs::msg::Image>(
    image_topic, sensor_qos,
    std::bind(&DecodeNode::onImage, this, std::placeholders::_1));
  info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    info_topic, sensor_qos,
    std::bind(&DecodeNode::onInfo, this, std::placeholders::_1));

  debug_pub_  = create_publisher<sensor_msgs::msg::Image>("/charuco/debug_image", 10);
  pose_pub_   = create_publisher<geometry_msgs::msg::PoseStamped>("/charuco/pose", 10);
  marker_pub_ = create_publisher<visualization_msgs::msg::Marker>("/charuco/marker", 10);

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  RCLCPP_INFO(get_logger(),
              "decode_node 启动：板 %dx%d，格子 %.3f m，marker %.3f m，board_frame='%s'",
              squares_x_, squares_y_, square_length_, marker_length_, board_frame_.c_str());
}

void DecodeNode::onInfo(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & msg)
{
  if (msg->k[0] == 0.0) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                         "CameraInfo 未标定（k[0]==0），无法解位姿");
    return;
  }

  K_ = cv::Mat(3, 3, CV_64F);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      K_.at<double>(r, c) = msg->k[static_cast<size_t>(r * 3 + c)];
    }
  }

  if (msg->d.empty()) {
    D_ = cv::Mat::zeros(1, 5, CV_64F);
  } else {
    D_ = cv::Mat(1, static_cast<int>(msg->d.size()), CV_64F);
    for (size_t i = 0; i < msg->d.size(); ++i) {
      D_.at<double>(0, static_cast<int>(i)) = msg->d[i];
    }
  }

  has_intrinsics_ = true;
}

void DecodeNode::onImage(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
{
  cv_bridge::CvImageConstPtr cv_ptr;
  try {
    cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_ERROR(get_logger(), "cv_bridge 转换失败：%s", e.what());
    return;
  }
  if (cv_ptr->image.empty()) {
    return;
  }

  if (!has_intrinsics_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "还没收到有效的 CameraInfo，跳过本帧");
    return;
  }

  cv::Mat vis = cv_ptr->image.clone();

  cv::Mat gray, clean;
  cv::cvtColor(vis, gray, cv::COLOR_BGR2GRAY);
  const int k = (blur_ksize_ % 2 == 1) ? blur_ksize_ : blur_ksize_ + 1;
  cv::GaussianBlur(gray, clean, cv::Size(k, k), 0);

  std::vector<std::vector<cv::Point2f>> corners;
  std::vector<int> ids;
  cv::aruco::detectMarkers(clean, dictionary_, corners, ids, params_);

  bool pose_ok = false;
  bool pose_dropped = false;

  if (!ids.empty()) {
    drawMarkerIds(vis, corners, ids);



    cv::Vec3d rvec, tvec;
    pose_ok = estimatePoseMulti(corners, ids, rvec, tvec);

    if (pose_ok) {
      if (filterPose(rvec, tvec)) {
        publishPose(msg->header, rvec, tvec);

        drawCenterAxes(vis, rvec, tvec);
      } else {
        pose_dropped = true;
      }
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "位姿求解失败");
    }
  } else {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "没检测到 marker");
  }

  const char * pose_str = !pose_ok ? "FAIL" : (pose_dropped ? "DROP" : "OK");
  const cv::Scalar hud_color = !pose_ok ? cv::Scalar(0, 165, 255)
                              : (pose_dropped ? cv::Scalar(0, 255, 255) : cv::Scalar(0, 255, 0));
  char text[160];
  std::snprintf(text, sizeof(text), "markers=%zu  pts=%zu  rms=%.2fpx  pose=%s",
                ids.size(), last_n_pts_, last_rms_, pose_str);
  cv::putText(vis, text, cv::Point(10, 26), cv::FONT_HERSHEY_SIMPLEX, 0.65,
              hud_color, 1, cv::LINE_AA);

  debug_pub_->publish(*cv_bridge::CvImage(msg->header, "bgr8", vis).toImageMsg());
}

void DecodeNode::publishPose(const std_msgs::msg::Header & header,
                             const cv::Vec3d & rvec,
                             const cv::Vec3d & tvec)
{
  cv::Mat R;
  cv::Rodrigues(rvec, R);

  const cv::Vec3d center_obj = boardCenterObj();
  const cv::Vec3d t_center = tvec + mat3mul(R, center_obj);

  tf2::Matrix3x3 m(R.at<double>(0, 0), R.at<double>(0, 1), R.at<double>(0, 2),
                   R.at<double>(1, 0), R.at<double>(1, 1), R.at<double>(1, 2),
                   R.at<double>(2, 0), R.at<double>(2, 1), R.at<double>(2, 2));
  tf2::Quaternion q;
  m.getRotation(q);
  q.normalize();

  std_msgs::msg::Header out_header = header;
  if (out_header.frame_id.empty()) {
    out_header.frame_id = "camera_optical_frame";
  }

  geometry_msgs::msg::TransformStamped tfs;
  tfs.header = out_header;
  tfs.child_frame_id = board_frame_;
  tfs.transform.translation.x = t_center[0];
  tfs.transform.translation.y = t_center[1];
  tfs.transform.translation.z = t_center[2];
  tfs.transform.rotation.x = q.x();
  tfs.transform.rotation.y = q.y();
  tfs.transform.rotation.z = q.z();
  tfs.transform.rotation.w = q.w();
  tf_broadcaster_->sendTransform(tfs);

  geometry_msgs::msg::PoseStamped ps;
  ps.header = out_header;
  ps.pose.position.x = tfs.transform.translation.x;
  ps.pose.position.y = tfs.transform.translation.y;
  ps.pose.position.z = tfs.transform.translation.z;
  ps.pose.orientation = tfs.transform.rotation;
  pose_pub_->publish(ps);

  visualization_msgs::msg::Marker mk;
  mk.header = out_header;
  mk.ns = "charuco";
  mk.id = 0;
  mk.type = visualization_msgs::msg::Marker::CUBE;
  mk.action = visualization_msgs::msg::Marker::ADD;
  mk.pose = ps.pose;
  mk.scale.x = squares_x_ * square_length_;
  mk.scale.y = squares_y_ * square_length_;
  mk.scale.z = 0.002;
  mk.color.r = 0.2f;
  mk.color.g = 1.0f;
  mk.color.b = 0.4f;
  mk.color.a = 0.5f;
  mk.lifetime = rclcpp::Duration(0, static_cast<uint32_t>(3e8));
  marker_pub_->publish(mk);
}

void DecodeNode::drawCenterAxes(cv::Mat & img,
                                const cv::Vec3d & rvec,
                                const cv::Vec3d & tvec)
{
  cv::Mat R;
  cv::Rodrigues(rvec, R);

  const cv::Vec3d center_obj = boardCenterObj();
  const cv::Vec3d t_center = tvec + mat3mul(R, center_obj);

  cv::Mat rvec_m(rvec), tvec_m(t_center);
  const float axis_len = static_cast<float>(
    0.35 * std::min(squares_x_, squares_y_) * square_length_);
  cv::aruco::drawAxis(img, K_, D_, rvec_m, tvec_m, axis_len);

  std::vector<cv::Point3f> c3d{
    cv::Point3f(static_cast<float>(center_obj[0]),
                static_cast<float>(center_obj[1]), 0.0f)};
  std::vector<cv::Point2f> c2d;
  cv::projectPoints(c3d, rvec, tvec, K_, D_, c2d);
  if (!c2d.empty()) {
    const cv::Point p(cvRound(c2d[0].x), cvRound(c2d[0].y));
    cv::circle(img, p, 5, cv::Scalar(0, 255, 255), -1, cv::LINE_AA);
    cv::putText(img, "CENTER", p + cv::Point(8, -8),
                cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
  }
}

bool DecodeNode::estimatePoseMulti(const std::vector<std::vector<cv::Point2f>> & corners,
                                   const std::vector<int> & ids,
                                   cv::Vec3d & rvec_out,
                                   cv::Vec3d & tvec_out)
{
  std::vector<cv::Point3f> obj;
  std::vector<cv::Point2f> img;
  for (size_t m = 0; m < corners.size() && m < ids.size(); ++m) {
    const int id = ids[m];
    if (id < 0 || static_cast<size_t>(id) >= board_->objPoints.size()) {
      continue;
    }
    const auto & op = board_->objPoints[static_cast<size_t>(id)];
    const auto & ip = corners[m];
    const int row = static_cast<int>(std::lround(op[0].y / square_length_ - 0.5));
    const float parity_shift = static_cast<float>(
      (row % 2 == 0) ? -square_length_ : square_length_);
    for (size_t k = 0; k < 4; ++k) {
      obj.push_back(cv::Point3f(op[k].x + parity_shift, op[k].y, 0.0f));
      img.push_back(ip[k]);
    }
  }
  if (obj.size() < 8) {
    return false;
  }

  std::vector<cv::Mat> rvecs, tvecs;
  int n = 0;
  try {
    n = cv::solvePnPGeneric(obj, img, K_, D_, rvecs, tvecs, false, cv::SOLVEPNP_IPPE);
  } catch (const cv::Exception &) {
    n = 0;
  }

  if (n <= 0 || rvecs.empty()) {
    return cv::aruco::estimatePoseBoard(corners, ids, board_, K_, D_,
                                        rvec_out, tvec_out, false) > 0;
  }

  std::vector<double> rms(rvecs.size(), 1e18);
  for (size_t k = 0; k < rvecs.size(); ++k) {
    std::vector<cv::Point2f> proj;
    cv::projectPoints(obj, rvecs[k], tvecs[k], K_, D_, proj);
    double sum = 0.0;
    for (size_t i = 0; i < proj.size(); ++i) {
      const cv::Point2f d = proj[i] - img[i];
      sum += static_cast<double>(d.x) * d.x + static_cast<double>(d.y) * d.y;
    }
    rms[k] = std::sqrt(sum / static_cast<double>(proj.size()));
  }

  double min_rms = 1e18;
  for (double v : rms) {
    min_rms = std::min(min_rms, v);
  }

  if (max_reproj_error_ > 0.0 && min_rms > max_reproj_error_) {
    return false;
  }

  int best = 0;
  cv::Mat Rp;
  if (has_prev_pose_) {
    cv::Rodrigues(prev_rvec_, Rp);
  }

  if (!has_prev_pose_ || rvecs.size() == 1) {
    double min_r = 1e18;
    for (size_t k = 0; k < rvecs.size(); ++k) {
      if (rms[k] < min_r) {
        min_r = rms[k];
        best = static_cast<int>(k);
      }
    }
  } else {
    int best_cont = 0;
    double best_score = 1e18;
    for (size_t k = 0; k < rvecs.size(); ++k) {
      cv::Mat R;
      cv::Rodrigues(rvecs[k], R);
      const cv::Mat dR = R.t() * Rp;
      double cs = (dR.at<double>(0, 0) + dR.at<double>(1, 1) + dR.at<double>(2, 2) - 1.0) * 0.5;
      cs = std::min(1.0, std::max(-1.0, cs));
      const double ang = std::acos(cs) * 180.0 / CV_PI;
      const cv::Vec3d tv(tvecs[k].at<double>(0), tvecs[k].at<double>(1),
                         tvecs[k].at<double>(2));
      const double score = ang + 100.0 * cv::norm(tv - prev_tvec_);
      if (score < best_score) {
        best_score = score;
        best_cont = static_cast<int>(k);
      }
    }

    if (rms[static_cast<size_t>(best_cont)] <= min_rms + 5.0) {
      best = best_cont;
    } else {
      double min_r = 1e18;
      for (size_t k = 0; k < rvecs.size(); ++k) {
        if (rms[k] < min_r) {
          min_r = rms[k];
          best = static_cast<int>(k);
        }
      }
    }
  }

  const size_t b = static_cast<size_t>(best);
  rvec_out = cv::Vec3d(rvecs[b].at<double>(0), rvecs[b].at<double>(1), rvecs[b].at<double>(2));
  tvec_out = cv::Vec3d(tvecs[b].at<double>(0), tvecs[b].at<double>(1), tvecs[b].at<double>(2));
  std::vector<cv::Point2f> proj;
  cv::projectPoints(obj, rvec_out, tvec_out, K_, D_, proj);
  double sum = 0.0;
  for (size_t i = 0; i < proj.size(); ++i) {
    const cv::Point2f dd = proj[i] - img[i];
    sum += static_cast<double>(dd.x) * dd.x + static_cast<double>(dd.y) * dd.y;
  }
  last_n_pts_ = obj.size();
  last_rms_ = proj.empty() ? 0.0 : std::sqrt(sum / static_cast<double>(proj.size()));
  return true;
}

cv::Vec3d DecodeNode::boardCenterObj() const
{
  return cv::Vec3d(0.5 * squares_x_ * square_length_ + center_off_x_,
                   0.5 * squares_y_ * square_length_ + center_off_y_,
                   0.0);
}

bool DecodeNode::filterPose(cv::Vec3d & rvec, cv::Vec3d & tvec)
{
  if (!has_prev_pose_) {
    prev_rvec_ = rvec;
    prev_tvec_ = tvec;
    has_prev_pose_ = true;
    return true;
  }

  cv::Mat R_new, R_prev;
  cv::Rodrigues(rvec, R_new);
  cv::Rodrigues(prev_rvec_, R_prev);

  const double d_pos = cv::norm(tvec - prev_tvec_);

  const cv::Mat dR = R_new.t() * R_prev;
  double cos_th = (dR.at<double>(0, 0) + dR.at<double>(1, 1) + dR.at<double>(2, 2) - 1.0) * 0.5;
  cos_th = std::min(1.0, std::max(-1.0, cos_th));
  const double d_ang = std::acos(cos_th) * 180.0 / CV_PI;

  const bool over_pos = (max_pos_jump_ > 0.0) && (d_pos > max_pos_jump_);
  const bool over_ang = (max_angle_jump_ > 0.0) && (d_ang > max_angle_jump_);

  if (over_pos || over_ang) {
    ++n_drop_consec_;
    if (n_drop_consec_ <= max_drop_frames_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "位姿跳变超限（Δpos=%.3f m / Δang=%.1f°），丢弃本帧",
                           d_pos, d_ang);
      return false;
    }

    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "连续 %d 帧超限，判定基准过期，重新同步（Δpos=%.3f m / Δang=%.1f°）",
                         n_drop_consec_, d_pos, d_ang);
    n_drop_consec_ = 0;
    prev_rvec_ = rvec;
    prev_tvec_ = tvec;
    return true;
  }

  n_drop_consec_ = 0;
  if (smooth_alpha_ > 0.0 && smooth_alpha_ < 1.0) {
    tvec = prev_tvec_ + (tvec - prev_tvec_) * smooth_alpha_;

    tf2::Quaternion q_prev, q_new;
    quatFromMat(R_prev, q_prev);
    quatFromMat(R_new, q_new);
    tf2::Quaternion q_out = q_prev.slerp(q_new, smooth_alpha_);
    q_out.normalize();

    const double qx = q_out.x(), qy = q_out.y(), qz = q_out.z(), qw = q_out.w();
    cv::Mat R_out(3, 3, CV_64F);
    R_out.at<double>(0, 0) = 1.0 - 2.0 * (qy * qy + qz * qz);
    R_out.at<double>(0, 1) = 2.0 * (qx * qy - qz * qw);
    R_out.at<double>(0, 2) = 2.0 * (qx * qz + qy * qw);
    R_out.at<double>(1, 0) = 2.0 * (qx * qy + qz * qw);
    R_out.at<double>(1, 1) = 1.0 - 2.0 * (qx * qx + qz * qz);
    R_out.at<double>(1, 2) = 2.0 * (qy * qz - qx * qw);
    R_out.at<double>(2, 0) = 2.0 * (qx * qz - qy * qw);
    R_out.at<double>(2, 1) = 2.0 * (qy * qz + qx * qw);
    R_out.at<double>(2, 2) = 1.0 - 2.0 * (qx * qx + qy * qy);
    cv::Rodrigues(R_out, rvec);
  }

  prev_rvec_ = rvec;
  prev_tvec_ = tvec;
  return true;
}

cv::Ptr<cv::aruco::Dictionary> DecodeNode::dict_from_name(const std::string & name)
{
  static const std::map<std::string, int> table{
    {"DICT_4X4_50", cv::aruco::DICT_4X4_50},
    {"DICT_4X4_100", cv::aruco::DICT_4X4_100},
    {"DICT_4X4_250", cv::aruco::DICT_4X4_250},
    {"DICT_4X4_1000", cv::aruco::DICT_4X4_1000},
    {"DICT_5X5_50", cv::aruco::DICT_5X5_50},
    {"DICT_5X5_100", cv::aruco::DICT_5X5_100},
    {"DICT_5X5_250", cv::aruco::DICT_5X5_250},
    {"DICT_5X5_1000", cv::aruco::DICT_5X5_1000},
    {"DICT_6X6_50", cv::aruco::DICT_6X6_50},
    {"DICT_6X6_100", cv::aruco::DICT_6X6_100},
    {"DICT_6X6_250", cv::aruco::DICT_6X6_250},
    {"DICT_6X6_1000", cv::aruco::DICT_6X6_1000},
    {"DICT_7X7_50", cv::aruco::DICT_7X7_50},
    {"DICT_7X7_100", cv::aruco::DICT_7X7_100},
    {"DICT_7X7_250", cv::aruco::DICT_7X7_250},
    {"DICT_7X7_1000", cv::aruco::DICT_7X7_1000},
    {"DICT_ARUCO_ORIGINAL", cv::aruco::DICT_ARUCO_ORIGINAL},
  };

  auto it = table.find(name);
  if (it == table.end()) {
    RCLCPP_ERROR(get_logger(), "未知字典 '%s'，回退到 DICT_4X4_50", name.c_str());
    return cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
  }
  return cv::aruco::getPredefinedDictionary(it->second);
}

std::shared_ptr<rclcpp::Node> make_decode_node(const rclcpp::NodeOptions & options)
{
  return std::make_shared<DecodeNode>(options);
}

}

RCLCPP_COMPONENTS_REGISTER_NODE(decode_node::DecodeNode)
