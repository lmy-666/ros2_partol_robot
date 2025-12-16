#include <chrono>
#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/empty.hpp>

class CostmapCleaner : public rclcpp::Node
{
public:
  CostmapCleaner()
  : rclcpp::Node("costmap_cleaner")
  {
    this->declare_parameter<std::string>("initial_pose_topic", "/initialpose");
    this->declare_parameter<std::string>("clear_costmap_service", "/clear_entirely_global_costmap");

    initial_pose_topic_ = this->get_parameter("initial_pose_topic").as_string();
    clear_service_name_ = this->get_parameter("clear_costmap_service").as_string();

    clear_costmaps_client_ = this->create_client<std_srvs::srv::Empty>(clear_service_name_);

    initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      initial_pose_topic_, rclcpp::SensorDataQoS(),
      std::bind(&CostmapCleaner::initialPoseCallback, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Costmap cleaner listening on '%s' and calling '%s'",
      initial_pose_topic_.c_str(), clear_service_name_.c_str());
  }

private:
  void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr /*msg*/)
  {
    if (!clear_costmaps_client_->wait_for_service(std::chrono::milliseconds(500))) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Clear costmap service '%s' not available yet", clear_service_name_.c_str());
      return;
    }

    auto request = std::make_shared<std_srvs::srv::Empty::Request>();
    auto future = clear_costmaps_client_->async_send_request(request);

    (void)future;
    RCLCPP_INFO(get_logger(), "Triggered costmap clearing via '%s'", clear_service_name_.c_str());
  }

  std::string initial_pose_topic_;
  std::string clear_service_name_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr clear_costmaps_client_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CostmapCleaner>());
  rclcpp::shutdown();
  return 0;
}
