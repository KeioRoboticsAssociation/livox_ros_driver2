// Copyright 2026 IBO-ASV

#include "livox_imu_scaler.hpp"

#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "rclcpp_components/register_node_macro.hpp"

namespace livox_ros
{

LivoxImuScaler::LivoxImuScaler(const rclcpp::NodeOptions & options)
: Node("livox_imu_scaler", options)
{
  const auto input_topic = declare_parameter<std::string>("input_topic", "/livox/imu_raw");
  const auto output_topic = declare_parameter<std::string>("output_topic", "/livox/imu");
  acceleration_scale_ = declare_parameter<double>("acceleration_scale", 9.80665);

  if (!std::isfinite(acceleration_scale_) || acceleration_scale_ <= 0.0) {
    throw std::invalid_argument("acceleration_scale must be finite and positive");
  }
  if (input_topic == output_topic) {
    throw std::invalid_argument("input_topic and output_topic must be different");
  }

  const auto qos = rclcpp::SensorDataQoS();
  publisher_ = create_publisher<sensor_msgs::msg::Imu>(output_topic, qos);
  subscription_ = create_subscription<sensor_msgs::msg::Imu>(
    input_topic, qos, std::bind(&LivoxImuScaler::onImu, this, std::placeholders::_1));

  RCLCPP_INFO(
    get_logger(), "Scaling Livox acceleration from '%s' by %.8f and publishing '%s'",
    input_topic.c_str(), acceleration_scale_, output_topic.c_str());
}

void LivoxImuScaler::onImu(const sensor_msgs::msg::Imu::ConstSharedPtr message)
{
  auto scaled = std::make_unique<sensor_msgs::msg::Imu>(*message);
  scaled->linear_acceleration.x *= acceleration_scale_;
  scaled->linear_acceleration.y *= acceleration_scale_;
  scaled->linear_acceleration.z *= acceleration_scale_;

  // MID-360 supplies angular velocity and acceleration, but no orientation.
  // Mark orientation unavailable when the vendor message contains its default
  // zero quaternion and zero covariance.
  if (scaled->orientation.x == 0.0 && scaled->orientation.y == 0.0 &&
    scaled->orientation.z == 0.0 && scaled->orientation.w == 0.0)
  {
    scaled->orientation_covariance[0] = -1.0;
  }

  publisher_->publish(std::move(scaled));
}

}  // namespace livox_ros

RCLCPP_COMPONENTS_REGISTER_NODE(livox_ros::LivoxImuScaler)
