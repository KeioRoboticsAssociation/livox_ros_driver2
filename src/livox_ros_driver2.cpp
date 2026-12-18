//
// The MIT License (MIT)
//
// Copyright (c) 2022 Livox. All rights reserved.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//

#include <iostream>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
#include <csignal>
#include <thread>

#include "include/livox_ros_driver2.h"
#include "include/ros_headers.h"
#include "driver_node.h"
#include "lddc.h"
#include "lds_lidar.h"
#include "comm/comm.h"
#include "comm/pub_handler.h"

using namespace livox_ros;

namespace livox_ros
{
DriverNode::DriverNode(const rclcpp::NodeOptions & node_options)
: Node("livox_driver_node", node_options)
{
  DRIVER_INFO(*this, "Livox Ros Driver2 Version: %s", LIVOX_ROS_DRIVER2_VERSION_STRING);

  /** Init default system parameter */
  int xfer_format = kPointCloud2Msg;
  int multi_topic = 0;
  int data_src = kSourceRawLidar;
  double publish_freq = 10.0; /* Hz */
  int output_type = kOutputToRos;
  std::string frame_id;

  this->declare_parameter("xfer_format", xfer_format);
  this->declare_parameter("multi_topic", 0);
  this->declare_parameter("data_src", data_src);
  this->declare_parameter("publish_freq", 10.0);
  this->declare_parameter("output_data_type", output_type);
  this->declare_parameter("frame_id", "frame_default");
  this->declare_parameter("user_config_path", "path_default");
  this->declare_parameter("cmdline_input_bd_code", "000000000000001");
  this->declare_parameter("lvx_file_path", "/home/livox/livox_test.lvx");

  this->get_parameter("xfer_format", xfer_format);
  this->get_parameter("multi_topic", multi_topic);
  this->get_parameter("data_src", data_src);
  this->get_parameter("publish_freq", publish_freq);
  this->get_parameter("output_data_type", output_type);
  this->get_parameter("frame_id", frame_id);

  if (publish_freq > 100.0) {
    publish_freq = 100.0;
  } else if (publish_freq < 0.5) {
    publish_freq = 0.5;
  } else {
    publish_freq = publish_freq;
  }

  future_ = exit_signal_.get_future();

  /** Time sync policy and monitoring; must be set before lidar data arrives. */
  SetupTimeSync();

  /** Lidar data distribute control and lidar data source set */
  lddc_ptr_ = std::make_unique<Lddc>(xfer_format, multi_topic, data_src, output_type, publish_freq, frame_id);
  lddc_ptr_->SetRosNode(this);

  if (data_src == kSourceRawLidar) {
    DRIVER_INFO(*this, "Data Source is raw lidar.");

    std::string user_config_path;
    this->get_parameter("user_config_path", user_config_path);
    DRIVER_INFO(*this, "Config file : %s", user_config_path.c_str());

    std::string cmdline_bd_code;
    this->get_parameter("cmdline_input_bd_code", cmdline_bd_code);

    LdsLidar *read_lidar = LdsLidar::GetInstance(publish_freq);
    lddc_ptr_->RegisterLds(static_cast<Lds *>(read_lidar));

    if ((read_lidar->InitLdsLidar(user_config_path))) {
      DRIVER_INFO(*this, "Init lds lidar success!");
    } else {
      DRIVER_ERROR(*this, "Init lds lidar fail!");
    }
  } else {
    DRIVER_ERROR(*this, "Invalid data src (%d), please check the launch file", data_src);
  }

  pointclouddata_poll_thread_ = std::make_shared<std::thread>(&DriverNode::PointCloudDataPollThread, this);
  imudata_poll_thread_ = std::make_shared<std::thread>(&DriverNode::ImuDataPollThread, this);
}

}  // namespace livox_ros

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(livox_ros::DriverNode)

namespace livox_ros
{
namespace
{
diagnostic_msgs::msg::KeyValue MakeKeyValue(const std::string & key, const std::string & value)
{
  diagnostic_msgs::msg::KeyValue kv;
  kv.key = key;
  kv.value = value;
  return kv;
}

std::string FormatDouble(const char * fmt, double value)
{
  char buf[64];
  snprintf(buf, sizeof(buf), fmt, value);
  return std::string(buf);
}

std::string TimeTypeText(uint8_t time_type)
{
  return std::to_string(static_cast<unsigned>(time_type)) + " (" + TimeTypeName(time_type) + ")";
}
}  // namespace

void DriverNode::SetupTimeSync()
{
  std::string time_sync_policy = "fallback";
  double max_time_offset_ms = TimeSyncMonitor::kDefaultMaxOffsetMs;
  bool publish_time_sync_diagnostics = true;

  this->declare_parameter("time_sync_policy", time_sync_policy);
  this->declare_parameter("max_time_offset_ms", max_time_offset_ms);
  this->declare_parameter("publish_time_sync_diagnostics", publish_time_sync_diagnostics);

  this->get_parameter("time_sync_policy", time_sync_policy);
  this->get_parameter("max_time_offset_ms", max_time_offset_ms);
  this->get_parameter("publish_time_sync_diagnostics", publish_time_sync_diagnostics);

  TimeSyncPolicy policy = TimeSyncPolicy::kFallback;
  if (!ParseTimeSyncPolicy(time_sync_policy, policy)) {
    DRIVER_WARN(*this, "Invalid time_sync_policy '%s' (use 'fallback' or 'require'), using 'fallback'.",
                time_sync_policy.c_str());
    policy = TimeSyncPolicy::kFallback;
  }
  if (!(max_time_offset_ms > 0.0) || !std::isfinite(max_time_offset_ms)) {
    DRIVER_WARN(*this, "Invalid max_time_offset_ms %f, using %.1f.", max_time_offset_ms,
                TimeSyncMonitor::kDefaultMaxOffsetMs);
    max_time_offset_ms = TimeSyncMonitor::kDefaultMaxOffsetMs;
  }

  TimeSyncMonitor & monitor = pub_handler().time_sync_monitor();
  monitor.Configure(policy, max_time_offset_ms);
  rclcpp::Logger logger = this->get_logger();
  monitor.SetLogCallback([logger](TimeSyncLogLevel level, const std::string & message) {
      switch (level) {
        case TimeSyncLogLevel::kInfo:
          RCLCPP_INFO(logger, "%s", message.c_str());
          break;
        case TimeSyncLogLevel::kWarn:
          RCLCPP_WARN(logger, "%s", message.c_str());
          break;
        case TimeSyncLogLevel::kError:
          RCLCPP_ERROR(logger, "%s", message.c_str());
          break;
      }
    });

  DRIVER_INFO(*this, "Time sync: policy %s, max_time_offset_ms %.1f, diagnostics %s",
              TimeSyncPolicyName(policy), max_time_offset_ms,
              publish_time_sync_diagnostics ? "on" : "off");

  if (publish_time_sync_diagnostics) {
    diagnostics_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", rclcpp::QoS(10));
    diagnostics_timer_ = this->create_wall_timer(
      std::chrono::seconds(1), [this]() {PublishTimeSyncDiagnostics();});
  }
}

void DriverNode::PublishTimeSyncDiagnostics()
{
  using diagnostic_msgs::msg::DiagnosticStatus;

  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = this->now();
  const std::string prefix = std::string(this->get_name()) + ": time sync";
  const std::vector<TimeSyncStatus> statuses = pub_handler().time_sync_monitor().Report();

  if (statuses.empty()) {
    DiagnosticStatus status;
    status.name = prefix;
    status.hardware_id = "livox";
    status.level = DiagnosticStatus::ERROR;
    status.message = "no packets received from any lidar yet";
    array.status.push_back(status);
  }

  for (const TimeSyncStatus & st : statuses) {
    const std::string ip = IpNumToString(st.handle);
    DiagnosticStatus status;
    status.name = prefix + " " + ip;
    status.hardware_id = ip;
    switch (st.level) {
      case TimeSyncLevel::kOk:
        status.level = DiagnosticStatus::OK;
        break;
      case TimeSyncLevel::kWarn:
        status.level = DiagnosticStatus::WARN;
        break;
      case TimeSyncLevel::kError:
      default:
        status.level = DiagnosticStatus::ERROR;
        break;
    }
    status.message = st.message;

    auto & v = status.values;
    v.push_back(MakeKeyValue("time_sync_type", TimeTypeText(st.time_type)));
    v.push_back(MakeKeyValue("time_sync_policy",
                             TimeSyncPolicyName(pub_handler().time_sync_monitor().policy())));
    v.push_back(MakeKeyValue("offset_median_ms",
                             st.has_offset ? FormatDouble("%.3f", st.offset_median_ms) : "n/a"));
    v.push_back(MakeKeyValue("offset_max_abs_ms",
                             st.has_offset ? FormatDouble("%.3f", st.offset_max_abs_ms) : "n/a"));
    v.push_back(MakeKeyValue("max_time_offset_ms",
                             FormatDouble("%.1f", pub_handler().time_sync_monitor().max_offset_ms())));
    v.push_back(MakeKeyValue("seconds_since_last_packet",
                             FormatDouble("%.3f", st.seconds_since_last_packet)));
    v.push_back(MakeKeyValue("packets_since_last_report", std::to_string(st.packets)));
    v.push_back(MakeKeyValue("unsynced_packets_since_last_report",
                             std::to_string(st.unsynced_packets)));
    v.push_back(MakeKeyValue("unsynced_packets_total", std::to_string(st.unsynced_packets_total)));
    v.push_back(MakeKeyValue("dropped_packets_total", std::to_string(st.dropped_packets_total)));
    v.push_back(MakeKeyValue("dropped_partial_frames_total",
                             std::to_string(st.dropped_frames_total)));
    v.push_back(MakeKeyValue("dropped_partial_frame_points_total",
                             std::to_string(st.dropped_points_total)));
    v.push_back(MakeKeyValue("sync_switches_total", std::to_string(st.sync_switches_total)));
    v.push_back(MakeKeyValue("last_sync_switch",
                             st.has_last_switch ?
                             FormatDouble("%.1f s ago", st.seconds_since_last_switch) + " (" +
                             TimeTypeText(st.last_switch_from) + " -> " +
                             TimeTypeText(st.last_switch_to) + ")" :
                             "never"));
    v.push_back(MakeKeyValue("offset_warning_packets_total",
                             std::to_string(st.offset_warnings_total)));
    v.push_back(MakeKeyValue("time_backward_jumps_total", std::to_string(st.backward_jumps_total)));
    array.status.push_back(status);
  }

  diagnostics_pub_->publish(array);
}

}  // namespace livox_ros


void DriverNode::PointCloudDataPollThread()
{
  std::future_status status;
  std::this_thread::sleep_for(std::chrono::seconds(3));
  do {
    lddc_ptr_->DistributePointCloudData();
    status = future_.wait_for(std::chrono::microseconds(0));
  } while (status == std::future_status::timeout);
}

void DriverNode::ImuDataPollThread()
{
  std::future_status status;
  std::this_thread::sleep_for(std::chrono::seconds(3));
  do {
    lddc_ptr_->DistributeImuData();
    status = future_.wait_for(std::chrono::microseconds(0));
  } while (status == std::future_status::timeout);
}





















