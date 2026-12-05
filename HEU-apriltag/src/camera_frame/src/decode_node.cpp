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

class DecodeNode : public rclcpp::Node
{
public:
  explicit DecodeNode(const rclcpp::NodeOptions & options)
  : Node("decode_node", options)
  {

    squares_x_     = declare_parameter<int>("squares_x", 6);
    squares_y_     = declare_parameter<int>("squares_y", 6);
    square_length_ = declare_parameter<double>("square_length", 0.15);
    marker_length_ = declare_parameter<double>("marker_length", 0.12);
    board_frame_   = declare_parameter<std::string>("board_frame", "charuco_board");

    blur_ksize_    = declare_parameter<int>("blur_ksize", 5);

    // 连续性限制：与上一帧的偏差超过阈值就保持上一帧（防止坐标系突然跳）
    max_pos_jump_   = declare_parameter<double>("max_pos_jump", 0.15);    // 米/帧，<=0 关闭
    max_angle_jump_ = declare_parameter<double>("max_angle_jump", 20.0);  // 度/帧，<=0 关闭
    smooth_alpha_   = declare_parameter<double>("smooth_alpha", 0.85);    // EMA 系数，1.0=不平滑
    // 连续被拒多少帧后判定"上一帧失效"并重新同步（防止永久冻死）
    max_hold_frames_ = declare_parameter<int>("max_hold_frames", 8);

    // 中心补偿：如果板子在纸上印得不对称（比如下边留白比上边宽），
    // 可以用这两个参数把"坐标系原点"从几何中心挪到你想要的位置（单位：米，板坐标系）
    center_off_x_   = declare_parameter<double>("center_offset_x", 0.0);
    center_off_y_   = declare_parameter<double>("center_offset_y", 0.0);

    const auto dict_name = declare_parameter<std::string>("dictionary", "DICT_4X4_50");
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

private:

  void onInfo(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & msg)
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

  void onImage(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR(get_logger(), "cv_bridge 转换失败：%s", e.what());
      return;
    }
    if (cv_ptr->image.empty()) { return; }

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

    size_t n_charuco = 0;
    bool pose_ok = false;
    bool pose_held = false;

    if (!ids.empty()) {

      // 画 marker 框（绿）+ ID（白字黑描边）
      drawMarkerIds(vis, corners, ids);

      cv::Mat ch_corners, ch_ids;
      const int n = cv::aruco::interpolateCornersCharuco(
        corners, ids, clean, board_, ch_corners, ch_ids, K_, D_);
      n_charuco = static_cast<size_t>(std::max(n, 0));

      if (n_charuco >= 6) {

        cv::aruco::drawDetectedCornersCharuco(vis, ch_corners, cv::noArray(),
                                              cv::Scalar(0, 0, 255));

        cv::Vec3d rvec, tvec;
        pose_ok = estimatePoseMulti(ch_corners, ch_ids, rvec, tvec);

        if (pose_ok) {

          pose_held = !filterPose(rvec, tvec);

          publishPose(msg->header, rvec, tvec);

          drawCenterAxes(vis, rvec, tvec);
        } else {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "位姿求解失败");
        }
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "棋盘角点不足（%zu/6），需要看到更多 marker", n_charuco);
      }
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "没检测到 marker");
    }

    const char * pose_str = !pose_ok ? "FAIL" : (pose_held ? "HOLD" : "OK");
    const cv::Scalar hud_color = !pose_ok ? cv::Scalar(0, 165, 255)
                                : (pose_held ? cv::Scalar(0, 255, 255) : cv::Scalar(0, 255, 0));
    char text[160];
    std::snprintf(text, sizeof(text), "markers=%zu  charuco=%zu  pose=%s  hold=%zu",
                  ids.size(), n_charuco, pose_str, n_hold_);
    cv::putText(vis, text, cv::Point(10, 26), cv::FONT_HERSHEY_SIMPLEX, 0.65,
                hud_color, 1, cv::LINE_AA);

    debug_pub_->publish(*cv_bridge::CvImage(msg->header, "bgr8", vis).toImageMsg());
  }

  void publishPose(const std_msgs::msg::Header & header,
                   const cv::Vec3d & rvec, const cv::Vec3d & tvec)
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

  void drawCenterAxes(cv::Mat & img, const cv::Vec3d & rvec, const cv::Vec3d & tvec)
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

  // 用 IPPE 求出所有解（平面目标通常是 2 个：镜像解），
  // 选与上一帧最接近的那个 —— 从根上消除"姿态翻转"。
  bool estimatePoseMulti(const cv::Mat & chC, const cv::Mat & chI,
                         cv::Vec3d & rvec_out, cv::Vec3d & tvec_out)
  {
    std::vector<cv::Point3f> obj;
    std::vector<cv::Point2f> img;
    const auto & c3d = board_->chessboardCorners;
    for (int i = 0; i < chI.rows; ++i) {
      const int id = (chI.type() == CV_32S) ? chI.at<int>(i) : static_cast<int>(chI.at<short>(i));
      obj.push_back(c3d[static_cast<size_t>(id)]);
      img.push_back(chC.at<cv::Point2f>(i));
    }
    if (obj.size() < 4) {
      return false;
    }

    std::vector<cv::Mat> rvecs, tvecs;
    int n = 0;
    try {
      n = cv::solvePnPGeneric(obj, img, K_, D_, rvecs, tvecs, false, cv::SOLVEPNP_IPPE);
    } catch (const cv::Exception &) {
      n = 0;
    }

    if (n <= 0 || rvecs.empty()) {   // 退化时回退到 ChArUco 自带求解
      return cv::aruco::estimatePoseCharucoBoard(chC, chI, board_, K_, D_,
                                                 rvec_out, tvec_out, false);
    }

    int best = 0;
    if (has_prev_pose_) {
      double best_score = 1e18;
      cv::Mat Rp;
      cv::Rodrigues(prev_rvec_, Rp);
      for (size_t k = 0; k < rvecs.size(); ++k) {
        cv::Mat R;
        cv::Rodrigues(rvecs[k], R);
        const cv::Mat dR = R.t() * Rp;
        double cs = (dR.at<double>(0, 0) + dR.at<double>(1, 1) + dR.at<double>(2, 2) - 1.0) * 0.5;
        cs = std::min(1.0, std::max(-1.0, cs));
        const double ang = std::acos(cs) * 180.0 / CV_PI;
        const cv::Vec3d tv(tvecs[k].at<double>(0), tvecs[k].at<double>(1), tvecs[k].at<double>(2));
        const double score = ang + 100.0 * cv::norm(tv - prev_tvec_);
        if (score < best_score) {
          best_score = score;
          best = static_cast<int>(k);
        }
      }
    }

    rvec_out = cv::Vec3d(rvecs[static_cast<size_t>(best)].at<double>(0),
                         rvecs[static_cast<size_t>(best)].at<double>(1),
                         rvecs[static_cast<size_t>(best)].at<double>(2));
    tvec_out = cv::Vec3d(tvecs[static_cast<size_t>(best)].at<double>(0),
                         tvecs[static_cast<size_t>(best)].at<double>(1),
                         tvecs[static_cast<size_t>(best)].at<double>(2));
    return true;
  }

  // 板中心（板坐标系），可加用户补偿
  cv::Vec3d boardCenterObj() const
  {
    return cv::Vec3d(0.5 * squares_x_ * square_length_ + center_off_x_,
                     0.5 * squares_y_ * square_length_ + center_off_y_,
                     0.0);
  }

  // 连续性限制 + EMA 平滑。
  // 返回 false = 本帧偏差过大，已用上一帧姿态替换（坐标系保持不动）。
  bool filterPose(cv::Vec3d & rvec, cv::Vec3d & tvec)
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
      ++n_hold_;
      ++n_hold_consec_;
      if (n_hold_consec_ <= max_hold_frames_) {
        rvec = prev_rvec_;
        tvec = prev_tvec_;
        if (n_hold_ % 30 == 1) {
          RCLCPP_WARN(get_logger(),
                      "位姿跳变被拒绝（Δpos=%.3f m / Δang=%.1f°），保持上一帧（累计 %zu 次）",
                      d_pos, d_ang, n_hold_);
        }
        return false;
      }
      // 连续被拒太多次 → 说明"上一帧"本身很可能是错误解（比如镜像解），
      // 否则会永久冻死。这里放弃旧值，直接用当前位姿重新同步。
      RCLCPP_WARN(get_logger(),
                  "连续 %d 帧跳变被拒,判定上一帧失效,重新同步(Δpos=%.3f m / Δang=%.1f°）",
                  n_hold_consec_, d_pos, d_ang);
      n_hold_consec_ = 0;
      prev_rvec_ = rvec;
      prev_tvec_ = tvec;
      return true;
    }

    n_hold_consec_ = 0;

    if (smooth_alpha_ > 0.0 && smooth_alpha_ < 1.0) {
      tvec = prev_tvec_ + (tvec - prev_tvec_) * smooth_alpha_;

      tf2::Quaternion q_prev, q_new;
      quatFromMat(R_prev, q_prev);
      quatFromMat(R_new, q_new);
      tf2::Quaternion q_out = q_prev.slerp(q_new, smooth_alpha_);
      q_out.normalize();

      // 四元数 -> 旋转矩阵（手写，避免依赖 tf2 内部 API）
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

  static void quatFromMat(const cv::Mat & R, tf2::Quaternion & q)
  {
    tf2::Matrix3x3 m(R.at<double>(0, 0), R.at<double>(0, 1), R.at<double>(0, 2),
                     R.at<double>(1, 0), R.at<double>(1, 1), R.at<double>(1, 2),
                     R.at<double>(2, 0), R.at<double>(2, 1), R.at<double>(2, 2));
    m.getRotation(q);
    q.normalize();
  }

  // 画 marker 四边形（绿）+ ID（白字，带黑色描边，深浅背景都清楚）
  void drawMarkerIds(cv::Mat & img,
                     const std::vector<std::vector<cv::Point2f>> & corners,
                     const std::vector<int> & ids)
  {
    for (size_t i = 0; i < corners.size() && i < ids.size(); ++i) {
      const auto & c = corners[i];
      for (int j = 0; j < 4; ++j) {
        cv::line(img, c[j], c[(j + 1) % 4], cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
      }
      // 文字锚点：取最靠左上的那个角点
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
    }
  }

  cv::Ptr<cv::aruco::Dictionary> dict_from_name(const std::string & name)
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

  static cv::Vec3d mat3mul(const cv::Mat & R, const cv::Vec3d & v)
  {
    return cv::Vec3d(
      R.at<double>(0, 0) * v[0] + R.at<double>(0, 1) * v[1] + R.at<double>(0, 2) * v[2],
      R.at<double>(1, 0) * v[0] + R.at<double>(1, 1) * v[1] + R.at<double>(1, 2) * v[2],
      R.at<double>(2, 0) * v[0] + R.at<double>(2, 1) * v[1] + R.at<double>(2, 2) * v[2]);
  }

  int squares_x_{6};
  int squares_y_{6};
  double square_length_{0.15};
  double marker_length_{0.12};
  int blur_ksize_{5};
  double max_pos_jump_{0.15};
  double max_angle_jump_{20.0};
  double smooth_alpha_{0.85};
  double center_off_x_{0.0};
  double center_off_y_{0.0};
  int max_hold_frames_{8};
  size_t n_hold_consec_{0};
  std::string board_frame_{"charuco_board"};

  cv::Mat K_;
  cv::Mat D_;
  bool has_intrinsics_{false};

  // 连续性限制用：上一帧姿态
  bool has_prev_pose_{false};
  cv::Vec3d prev_rvec_;
  cv::Vec3d prev_tvec_;
  size_t n_hold_{0};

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

std::shared_ptr<rclcpp::Node> make_decode_node(const rclcpp::NodeOptions & options)
{
  return std::make_shared<DecodeNode>(options);
}

}

RCLCPP_COMPONENTS_REGISTER_NODE(decode_node::DecodeNode)
