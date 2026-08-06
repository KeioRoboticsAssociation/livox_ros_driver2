// Copyright 2026 IBO-ASV

#ifndef LIVOX_IMU_SCALER_HPP_
#define LIVOX_IMU_SCALER_HPP_

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace livox_ros
{

class LivoxImuScaler final : public rclcpp::Node
{
public:
  explicit LivoxImuScaler(const rclcpp::NodeOptions & options);

private:
  void onImu(const sensor_msgs::msg::Imu::ConstSharedPtr message);

  double acceleration_scale_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
};

}  // namespace livox_ros

#endif  // LIVOX_IMU_SCALER_HPP_
