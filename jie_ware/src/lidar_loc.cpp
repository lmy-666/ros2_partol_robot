#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/region_of_interest.hpp>
#include <std_srvs/srv/empty.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <opencv2/opencv.hpp>

class LidarLocalizationNode : public rclcpp::Node
{
public:
  LidarLocalizationNode()
  : rclcpp::Node("lidar_loc"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    this->declare_parameter<std::string>("map_topic", "map");
    this->declare_parameter<std::string>("initial_pose_topic", "initialpose");
    this->declare_parameter<std::string>("base_frame", "base_footprint");
    this->declare_parameter<std::string>("odom_frame", "odom");
    this->declare_parameter<std::string>("laser_frame", "laser");
    this->declare_parameter<std::string>("laser_topic", "scan");
    this->declare_parameter<std::string>("clear_costmap_service", "/clear_entirely_global_costmap");

    map_topic_ = this->get_parameter("map_topic").as_string();
    initial_pose_topic_ = this->get_parameter("initial_pose_topic").as_string();
    base_frame_ = this->get_parameter("base_frame").as_string();
    odom_frame_ = this->get_parameter("odom_frame").as_string();
    laser_frame_ = this->get_parameter("laser_frame").as_string();
    laser_topic_ = this->get_parameter("laser_topic").as_string();
    clear_costmap_service_ = this->get_parameter("clear_costmap_service").as_string();

    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic_, rclcpp::QoS(1).transient_local(),
      std::bind(&LidarLocalizationNode::mapCallback, this, std::placeholders::_1));

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      laser_topic_, rclcpp::SensorDataQoS(),
      std::bind(&LidarLocalizationNode::scanCallback, this, std::placeholders::_1));

    initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      initial_pose_topic_, rclcpp::QoS(1),
      std::bind(&LidarLocalizationNode::initialPoseCallback, this, std::placeholders::_1));

    clear_costmaps_client_ = this->create_client<std_srvs::srv::Empty>(clear_costmap_service_);

    pose_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(33), std::bind(&LidarLocalizationNode::poseTf, this));

    RCLCPP_INFO(get_logger(), "jie_ware lidar localization node started. map topic: '%s', laser: '%s'",
      map_topic_.c_str(), laser_topic_.c_str());
  }

private:
  void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    const double map_x = msg->pose.pose.position.x;
    const double map_y = msg->pose.pose.position.y;

    tf2::Quaternion q;
    tf2::fromMsg(msg->pose.pose.orientation, q);

    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

    if (map_msg_.info.resolution <= 0.0f) {
      RCLCPP_ERROR(get_logger(), "No valid map received yet, cannot apply initial pose.");
      return;
    }

    lidar_x_ = static_cast<float>(
      (map_x - map_msg_.info.origin.position.x) / map_msg_.info.resolution - map_roi_info_.x_offset);
    lidar_y_ = static_cast<float>(
      (map_y - map_msg_.info.origin.position.y) / map_msg_.info.resolution - map_roi_info_.y_offset);
    lidar_yaw_ = static_cast<float>(-yaw);
    clear_countdown_ = 30;
    has_initial_pose_ = true;
    data_queue_.clear();
  }

  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    map_msg_ = *msg;
    cropMap();
    processMap();

  }

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    scan_points_.clear();
    double angle = msg->angle_min;

    geometry_msgs::msg::TransformStamped transformStamped;
    try {
      transformStamped = tf_buffer_.lookupTransform(
        base_frame_, laser_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", ex.what());
      return;
    }

    tf2::Quaternion q_lidar;
    tf2::fromMsg(transformStamped.transform.rotation, q_lidar);

    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    tf2::Matrix3x3(q_lidar).getRPY(roll, pitch, yaw);

    const double tolerance = 0.1;
    const bool lidar_is_inverted = (std::abs(std::abs(roll) - M_PI) < tolerance) &&
      !(std::abs(std::abs(pitch) - M_PI) < tolerance);

    for (size_t i = 0; i < msg->ranges.size(); ++i) {
      const auto range = msg->ranges[i];
      if (range >= msg->range_min && range <= msg->range_max) {
        const float x_laser = static_cast<float>(range * std::cos(angle));
        const float y_laser = static_cast<float>(-range * std::sin(angle));

        geometry_msgs::msg::PointStamped point_laser;
        point_laser.header = msg->header;
        point_laser.header.frame_id = laser_frame_;
        point_laser.point.x = x_laser;
        point_laser.point.y = y_laser;

        geometry_msgs::msg::PointStamped point_base;
        tf2::doTransform(point_laser, point_base, transformStamped);

        float x = static_cast<float>(point_base.point.x / map_msg_.info.resolution);
        float y = static_cast<float>(point_base.point.y / map_msg_.info.resolution);
        if (lidar_is_inverted) {
          x = -x;
          y = -y;
        }
        scan_points_.emplace_back(x, y);
      }
      angle += msg->angle_increment;
    }

    if (scan_count_ == 0) {
      scan_count_++;
    }

    while (rclcpp::ok()) {
      if (map_cropped_.empty()) {
        break;
      }

      std::vector<cv::Point2f> transform_points;
      std::vector<cv::Point2f> clockwise_points;
      std::vector<cv::Point2f> counter_points;

      int max_sum = 0;
      float best_dx = 0.0f;
      float best_dy = 0.0f;
      float best_dyaw = 0.0f;

      for (const auto & point : scan_points_) {
        const float rotated_x =
          point.x * std::cos(lidar_yaw_) - point.y * std::sin(lidar_yaw_);
        const float rotated_y =
          point.x * std::sin(lidar_yaw_) + point.y * std::cos(lidar_yaw_);
        transform_points.emplace_back(rotated_x + lidar_x_, lidar_y_ - rotated_y);

        const float clockwise_yaw = lidar_yaw_ + deg_to_rad_;
        float c_rotated_x = point.x * std::cos(clockwise_yaw) - point.y * std::sin(clockwise_yaw);
        float c_rotated_y = point.x * std::sin(clockwise_yaw) + point.y * std::cos(clockwise_yaw);
        clockwise_points.emplace_back(c_rotated_x + lidar_x_, lidar_y_ - c_rotated_y);

        const float counter_yaw = lidar_yaw_ - deg_to_rad_;
        float cc_rotated_x = point.x * std::cos(counter_yaw) - point.y * std::sin(counter_yaw);
        float cc_rotated_y = point.x * std::sin(counter_yaw) + point.y * std::cos(counter_yaw);
        counter_points.emplace_back(cc_rotated_x + lidar_x_, lidar_y_ - cc_rotated_y);
      }

      const std::vector<cv::Point2f> offsets = {
        {0.f, 0.f}, {1.f, 0.f}, {-1.f, 0.f}, {0.f, 1.f}, {0.f, -1.f}};
      const std::vector<std::vector<cv::Point2f>> point_sets = {
        transform_points, clockwise_points, counter_points};
      const std::vector<float> yaw_offsets = {0.f, deg_to_rad_, -deg_to_rad_};

      for (size_t i = 0; i < offsets.size(); ++i) {
        for (size_t j = 0; j < point_sets.size(); ++j) {
          int sum = 0;
          for (const auto & point : point_sets[j]) {
            const float px = point.x + offsets[i].x;
            const float py = point.y + offsets[i].y;
            if (px >= 0 && py >= 0 &&
              px < map_temp_.cols &&
              py < map_temp_.rows)
            {
              sum += map_temp_.at<uchar>(static_cast<int>(py), static_cast<int>(px));
            }
          }
          if (sum > max_sum) {
            max_sum = sum;
            best_dx = offsets[i].x;
            best_dy = offsets[i].y;
            best_dyaw = yaw_offsets[j];
          }
        }
      }

      lidar_x_ += best_dx;
      lidar_y_ += best_dy;
      lidar_yaw_ += best_dyaw;

      if (check(lidar_x_, lidar_y_, lidar_yaw_)) {
        break;
      }
    }

    if (clear_countdown_ > -1) {
      clear_countdown_--;
    }
    if (clear_countdown_ == 0 && clear_costmaps_client_) {
      if (clear_costmaps_client_->wait_for_service(std::chrono::milliseconds(100))) {
        auto request = std::make_shared<std_srvs::srv::Empty::Request>();
        clear_costmaps_client_->async_send_request(request);
        RCLCPP_INFO(get_logger(), "Requested costmap clearing via '%s'", clear_costmap_service_.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "Clear costmap service '%s' not available", clear_costmap_service_.c_str());
      }
      clear_countdown_ = -1;
    }
  }

  bool check(float x, float y, float yaw)
  {
    if (x == 0.0f && y == 0.0f && yaw == 0.0f) {
      data_queue_.clear();
      return true;
    }

    data_queue_.emplace_back(x, y, yaw);
    if (data_queue_.size() > max_history_) {
      data_queue_.pop_front();
    }

    if (data_queue_.size() == max_history_) {
      const auto & first = data_queue_.front();
      const auto & last = data_queue_.back();
      const float dx = std::abs(std::get<0>(last) - std::get<0>(first));
      const float dy = std::abs(std::get<1>(last) - std::get<1>(first));
      const float dyaw = std::abs(std::get<2>(last) - std::get<2>(first));

      if (dx < 5.0f && dy < 5.0f && dyaw < 5.0f * deg_to_rad_) {
        data_queue_.clear();
        return true;
      }
    }

    return false;
  }

  cv::Mat createGradientMask(int size)
  {
    cv::Mat mask(size, size, CV_8UC1);
    const int center = size / 2;
    for (int y = 0; y < size; ++y) {
      for (int x = 0; x < size; ++x) {
        const double distance = std::hypot(x - center, y - center);
        const int value = cv::saturate_cast<uchar>(255 * std::max(0.0, 1.0 - distance / center));
        mask.at<uchar>(y, x) = static_cast<uchar>(value);
      }
    }
    return mask;
  }

  void cropMap()
  {
    if (map_msg_.info.width == 0 || map_msg_.info.height == 0) {
      return;
    }

    const auto info = map_msg_.info;

    int xMax = info.width / 2;
    int xMin = xMax;
    int yMax = info.height / 2;
    int yMin = yMax;
    bool first_point = true;

    cv::Mat map_raw(info.height, info.width, CV_8UC1, cv::Scalar(128));

    for (uint32_t y = 0; y < info.height; ++y) {
      for (uint32_t x = 0; x < info.width; ++x) {
        const size_t index = y * info.width + x;
        map_raw.at<uchar>(y, x) = static_cast<uchar>(map_msg_.data[index]);
        if (map_msg_.data[index] == 100) {
          if (first_point) {
            xMin = xMax = static_cast<int>(x);
            yMin = yMax = static_cast<int>(y);
            first_point = false;
            continue;
          }
          xMin = std::min(xMin, static_cast<int>(x));
          xMax = std::max(xMax, static_cast<int>(x));
          yMin = std::min(yMin, static_cast<int>(y));
          yMax = std::max(yMax, static_cast<int>(y));
        }
      }
    }

    const int cen_x = (xMin + xMax) / 2;
    const int cen_y = (yMin + yMax) / 2;

    int new_half_width = std::abs(xMax - xMin) / 2 + 50;
    int new_half_height = std::abs(yMax - yMin) / 2 + 50;
    int new_origin_x = cen_x - new_half_width;
    int new_origin_y = cen_y - new_half_height;
    int new_width = new_half_width * 2;
    int new_height = new_half_height * 2;

    if (new_origin_x < 0) {
      new_origin_x = 0;
    }
    if (new_origin_y < 0) {
      new_origin_y = 0;
    }
    if (new_origin_x + new_width > static_cast<int>(info.width)) {
      new_width = static_cast<int>(info.width) - new_origin_x;
    }
    if (new_origin_y + new_height > static_cast<int>(info.height)) {
      new_height = static_cast<int>(info.height) - new_origin_y;
    }

    cv::Rect roi(new_origin_x, new_origin_y, new_width, new_height);
    map_cropped_ = map_raw(roi).clone();

    map_roi_info_.x_offset = static_cast<uint32_t>(new_origin_x);
    map_roi_info_.y_offset = static_cast<uint32_t>(new_origin_y);
    map_roi_info_.width = static_cast<uint32_t>(new_width);
    map_roi_info_.height = static_cast<uint32_t>(new_height);
  }

  void processMap()
  {
    if (map_cropped_.empty()) {
      return;
    }

    map_temp_ = cv::Mat::zeros(map_cropped_.size(), CV_8UC1);
    const cv::Mat gradient_mask = createGradientMask(101);

    for (int y = 0; y < map_cropped_.rows; ++y) {
      for (int x = 0; x < map_cropped_.cols; ++x) {
        if (map_cropped_.at<uchar>(y, x) == 100) {
          const int left = std::max(0, x - 50);
          const int top = std::max(0, y - 50);
          const int right = std::min(map_cropped_.cols - 1, x + 50);
          const int bottom = std::min(map_cropped_.rows - 1, y + 50);

          cv::Rect roi(left, top, right - left + 1, bottom - top + 1);
          cv::Mat region = map_temp_(roi);

          const int mask_left = 50 - (x - left);
          const int mask_top = 50 - (y - top);
          cv::Rect mask_roi(mask_left, mask_top, roi.width, roi.height);
          cv::Mat mask = gradient_mask(mask_roi);

          cv::max(region, mask, region);
        }
      }
    }
  }

  void poseTf()
  {
    if (scan_count_ == 0 || !has_initial_pose_) {
      return;
    }
    if (map_cropped_.empty() || map_msg_.data.empty() || map_msg_.info.resolution <= 0.0) {
      return;
    }

    const double full_map_pixel_x = lidar_x_ + map_roi_info_.x_offset;
    const double full_map_pixel_y = lidar_y_ + map_roi_info_.y_offset;

    const double x_in_map_frame =
      full_map_pixel_x * map_msg_.info.resolution + map_msg_.info.origin.position.x;
    const double y_in_map_frame =
      full_map_pixel_y * map_msg_.info.resolution + map_msg_.info.origin.position.y;
    const double yaw_in_map_frame = -static_cast<double>(lidar_yaw_);

    tf2::Transform map_to_base;
    map_to_base.setOrigin(tf2::Vector3(x_in_map_frame, y_in_map_frame, 0.0));
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw_in_map_frame);
    map_to_base.setRotation(q);

    geometry_msgs::msg::TransformStamped odom_to_base_msg;
    try {
      odom_to_base_msg = tf_buffer_.lookupTransform(
        odom_frame_, base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Failed to lookup transform %s -> %s: %s", odom_frame_.c_str(), base_frame_.c_str(), ex.what());
      return;
    }

    tf2::Transform odom_to_base_tf;
    tf2::fromMsg(odom_to_base_msg.transform, odom_to_base_tf);
    const tf2::Transform map_to_odom = map_to_base * odom_to_base_tf.inverse();

    geometry_msgs::msg::TransformStamped map_to_odom_msg;
    map_to_odom_msg.header.stamp = this->now();
    map_to_odom_msg.header.frame_id = "map";
    map_to_odom_msg.child_frame_id = odom_frame_;
    map_to_odom_msg.transform = tf2::toMsg(map_to_odom);

    if (!tf_broadcaster_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(shared_from_this());
    }
    tf_broadcaster_->sendTransform(map_to_odom_msg);
  }

  static constexpr float deg_to_rad_ = static_cast<float>(M_PI / 180.0);
  static constexpr size_t max_history_ = 10;

  std::string map_topic_;
  std::string initial_pose_topic_;
  std::string base_frame_;
  std::string odom_frame_;
  std::string laser_frame_;
  std::string laser_topic_;
  std::string clear_costmap_service_;

  nav_msgs::msg::OccupancyGrid map_msg_;
  sensor_msgs::msg::RegionOfInterest map_roi_info_;
  cv::Mat map_cropped_;
  cv::Mat map_temp_;

  std::vector<cv::Point2f> scan_points_;
  std::deque<std::tuple<float, float, float>> data_queue_;

  float lidar_x_ = 250.0f;
  float lidar_y_ = 250.0f;
  float lidar_yaw_ = 0.0f;
  int clear_countdown_ = -1;
  int scan_count_ = 0;
  bool has_initial_pose_ = false;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr clear_costmaps_client_;
  rclcpp::TimerBase::SharedPtr pose_timer_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarLocalizationNode>());
  rclcpp::shutdown();
  return 0;
}
