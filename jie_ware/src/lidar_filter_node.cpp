#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

class LidarFilterNode : public rclcpp::Node
{
public:
  LidarFilterNode()
  : rclcpp::Node("lidar_filter_node")
  {
    this->declare_parameter<std::string>("source_topic", "/scan");
    this->declare_parameter<std::string>("pub_topic", "/scan_filtered");
    this->declare_parameter<double>("outlier_threshold", 0.1);

    source_topic_ = this->get_parameter("source_topic").as_string();
    pub_topic_ = this->get_parameter("pub_topic").as_string();
    outlier_threshold_ = this->get_parameter("outlier_threshold").as_double();

    scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(pub_topic_, rclcpp::SensorDataQoS());
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      source_topic_, rclcpp::SensorDataQoS(),
      std::bind(&LidarFilterNode::lidarCallback, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Filtering scans from '%s' to '%s' (threshold %.2f)",
      source_topic_.c_str(), pub_topic_.c_str(), outlier_threshold_);
  }

private:
  void lidarCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan)
  {
    const int n_ranges = static_cast<int>(scan->ranges.size());
    if (n_ranges < 3) {
      scan_pub_->publish(*scan);
      return;
    }

    sensor_msgs::msg::LaserScan new_scan = *scan;

    for (int i = 1; i < n_ranges - 1; ++i) {
      const float prev_range = new_scan.ranges[i - 1];
      const float current_range = new_scan.ranges[i];
      const float next_range = new_scan.ranges[i + 1];

      const bool current_valid = std::isfinite(current_range) &&
        current_range >= new_scan.range_min &&
        current_range <= new_scan.range_max;

      if (!current_valid) {
        continue;
      }

      if (std::abs(current_range - prev_range) > outlier_threshold_ &&
        std::abs(current_range - next_range) > outlier_threshold_)
      {
        new_scan.ranges[i] = std::numeric_limits<float>::infinity();
        if (!new_scan.intensities.empty() && static_cast<size_t>(i) < new_scan.intensities.size()) {
          new_scan.intensities[i] = 0.0f;
        }
      }
    }

    scan_pub_->publish(new_scan);
  }

  std::string source_topic_;
  std::string pub_topic_;
  double outlier_threshold_{0.1};

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarFilterNode>());
  rclcpp::shutdown();
  return 0;
}
