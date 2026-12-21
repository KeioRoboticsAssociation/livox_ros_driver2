//
// The MIT License (MIT)
//
// Copyright (c) 2026 Keio Robotics Association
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

// Per-lidar bookkeeping of the time synchronization state (PTP / gPTP / GPS).
//
// The driver stamps data with the device clock while the lidar reports a
// synchronized time_type (1 or 2) and with the host receive time otherwise.
// This class decides what to do with unsynchronized data (time_sync_policy),
// watches the difference between the device clock and the host clock, logs
// state changes and produces the per-lidar status published on /diagnostics.
// It has no ROS dependency so that it can be exercised without a ROS install.

#ifndef LIVOX_DRIVER_TIME_SYNC_MONITOR_H_
#define LIVOX_DRIVER_TIME_SYNC_MONITOR_H_

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace livox_ros {

// What to do with IMU and point packets whose time_type is 0 (no sync).
enum class TimeSyncPolicy : uint8_t {
  kFallback = 0,  // publish them, stamped with the host receive time
  kRequire = 1,   // drop them until the lidar is synchronized
};

bool ParseTimeSyncPolicy(const std::string &text, TimeSyncPolicy &policy);
const char *TimeSyncPolicyName(TimeSyncPolicy policy);

// time_type 1 (PTP / gPTP) and 2 (GPS) carry device time on a shared clock.
bool IsSyncedTimeType(uint8_t time_type);
const char *TimeTypeName(uint8_t time_type);

enum class TimeSyncLogLevel : uint8_t { kInfo, kWarn, kError };
using TimeSyncLogCallback = std::function<void(TimeSyncLogLevel, const std::string &)>;

// Same values as diagnostic_msgs/DiagnosticStatus OK / WARN / ERROR.
enum class TimeSyncLevel : uint8_t { kOk = 0, kWarn = 1, kError = 2 };

struct TimeSyncStatus {
  uint32_t handle = 0;
  TimeSyncLevel level = TimeSyncLevel::kOk;
  std::string message;

  uint8_t time_type = 0;                   // of the latest packet
  double seconds_since_last_packet = 0.0;

  // Since the previous report.
  uint64_t packets = 0;
  uint64_t unsynced_packets = 0;
  bool has_offset = false;                 // false when no synchronized packet arrived
  double offset_median_ms = 0.0;           // device time - host receive time
  double offset_max_abs_ms = 0.0;

  // Since start.
  uint64_t unsynced_packets_total = 0;
  uint64_t dropped_packets_total = 0;      // dropped by time_sync_policy=require
  uint64_t dropped_frames_total = 0;       // partial frames dropped on a time_type change
  uint64_t dropped_points_total = 0;
  uint64_t sync_switches_total = 0;        // time_type changes of the point stream
  bool has_last_switch = false;
  double seconds_since_last_switch = 0.0;
  uint8_t last_switch_from = 0;
  uint8_t last_switch_to = 0;
  uint64_t offset_warnings_total = 0;      // packets over max_time_offset_ms
  uint64_t backward_jumps_total = 0;       // device time going back by 1 ms or more
};

class TimeSyncMonitor {
 public:
  enum class Stream : uint8_t { kPoint = 0, kImu = 1 };

  static constexpr double kDefaultMaxOffsetMs = 50.0;
  static constexpr int64_t kBackwardJumpNs = 1000000;          // 1 ms
  static constexpr int64_t kWarnIntervalNs = 5000000000LL;     // 5 s
  static constexpr double kNoPacketErrorSeconds = 1.0;

  void Configure(TimeSyncPolicy policy, double max_offset_ms);
  TimeSyncPolicy policy() const;
  double max_offset_ms() const;

  // Receives the log lines. Without a callback they go to stdout / stderr.
  void SetLogCallback(TimeSyncLogCallback cb);

  // True when a packet with this time_type must not be published.
  bool ShouldDrop(uint8_t time_type) const;

  // Every IMU and point packet, on the SDK receive thread, as soon as it is
  // received. host_rx_ns is the host system_clock at reception.
  void OnPacket(uint32_t handle, Stream stream, uint8_t time_type,
                uint64_t device_time_ns, int64_t host_rx_ns);
  void OnDropped(uint32_t handle, uint64_t packets);

  // Point stream, on the frame assembly thread.
  void OnFirstPointPacket(uint32_t handle, uint8_t time_type);
  void OnPointTimeTypeSwitch(uint32_t handle, uint8_t from, uint8_t to, size_t dropped_points);

  // Status of every lidar seen so far. Starts a new statistics window.
  std::vector<TimeSyncStatus> Report();

 private:
  using SteadyTime = std::chrono::steady_clock::time_point;

  struct RateLimiter {
    bool fired = false;
    SteadyTime last;
    uint64_t suppressed = 0;
    // True when a message may be logged now; otherwise counts it as suppressed.
    bool Allow(SteadyTime now);
  };

  struct LidarState {
    bool has_packet = false;
    SteadyTime last_rx;
    uint8_t last_time_type = 0;

    uint64_t window_packets = 0;
    uint64_t window_unsynced = 0;
    std::vector<int64_t> window_offsets;

    uint64_t unsynced_total = 0;
    uint64_t dropped_packets_total = 0;
    uint64_t dropped_frames_total = 0;
    uint64_t dropped_points_total = 0;
    uint64_t switches_total = 0;
    bool has_last_switch = false;
    SteadyTime last_switch;
    uint8_t last_switch_from = 0;
    uint8_t last_switch_to = 0;
    uint64_t offset_warnings_total = 0;
    uint64_t backward_total = 0;

    bool has_prev[2] = {false, false};
    uint64_t prev_device_time[2] = {0, 0};
    uint8_t prev_time_type[2] = {0, 0};

    RateLimiter offset_warn;
    RateLimiter backward_warn;
  };

  static constexpr size_t kMaxWindowSamples = 8192;

  void Log(TimeSyncLogLevel level, const std::string &message);

  mutable std::mutex mutex_;
  std::map<uint32_t, LidarState> lidars_;
  std::atomic<uint8_t> policy_{static_cast<uint8_t>(TimeSyncPolicy::kFallback)};
  std::atomic<int64_t> max_offset_ns_{static_cast<int64_t>(kDefaultMaxOffsetMs * 1e6)};

  std::mutex log_mutex_;
  TimeSyncLogCallback log_cb_;
};

}  // namespace livox_ros

#endif  // LIVOX_DRIVER_TIME_SYNC_MONITOR_H_
