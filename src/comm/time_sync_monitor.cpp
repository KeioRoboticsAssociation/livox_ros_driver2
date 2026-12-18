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

#include "comm/time_sync_monitor.h"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <iostream>
#include <utility>

#include "comm/comm.h"

namespace livox_ros {

constexpr double TimeSyncMonitor::kDefaultMaxOffsetMs;
constexpr int64_t TimeSyncMonitor::kBackwardJumpNs;
constexpr int64_t TimeSyncMonitor::kWarnIntervalNs;
constexpr double TimeSyncMonitor::kNoPacketErrorSeconds;
constexpr size_t TimeSyncMonitor::kMaxWindowSamples;

namespace {

// TAI - UTC since 2017-01-01. A PTP master that distributes TAI makes the
// device clock run this much ahead of the host clock.
constexpr double kTaiUtcOffsetSeconds = 37.0;

std::string Format(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

std::string Format(const char *fmt, ...) {
  char buf[512];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  return std::string(buf);
}

std::string LidarName(uint32_t handle) {
  return "Lidar " + IpNumToString(handle);
}

std::string OffsetHint(int64_t offset_ns) {
  const double abs_s = std::fabs(static_cast<double>(offset_ns)) / 1e9;
  if (std::fabs(abs_s - kTaiUtcOffsetSeconds) < 0.5) {
    return " An offset of about 37 s means the PTP master distributes TAI instead of UTC:"
           " run phc2sys with -O 0 (see ptp/README.md).";
  }
  if (abs_s >= 1.0) {
    return " Check that the PTP master on this PC distributes this PC's clock"
           " (livox-ptp4l / livox-phc2sys, see ptp/README.md).";
  }
  return " Check the PTP master and the network between this PC and the lidar.";
}

std::string SuppressedNote(uint64_t suppressed) {
  if (suppressed == 0) {
    return "";
  }
  return Format(" (%llu similar packets since the last message)",
                static_cast<unsigned long long>(suppressed));
}

double SecondsBetween(std::chrono::steady_clock::time_point from,
                      std::chrono::steady_clock::time_point to) {
  return std::chrono::duration<double>(to - from).count();
}

}  // namespace

bool ParseTimeSyncPolicy(const std::string &text, TimeSyncPolicy &policy) {
  if (text == "fallback") {
    policy = TimeSyncPolicy::kFallback;
    return true;
  }
  if (text == "require") {
    policy = TimeSyncPolicy::kRequire;
    return true;
  }
  return false;
}

const char *TimeSyncPolicyName(TimeSyncPolicy policy) {
  return policy == TimeSyncPolicy::kRequire ? "require" : "fallback";
}

bool IsSyncedTimeType(uint8_t time_type) {
  return time_type == kTimestampTypeGptpOrPtp || time_type == kTimestampTypeGps;
}

const char *TimeTypeName(uint8_t time_type) {
  switch (time_type) {
    case kTimestampTypeNoSync:
      return "no sync";
    case kTimestampTypeGptpOrPtp:
      return "PTP/gPTP";
    case kTimestampTypeGps:
      return "GPS";
    default:
      return "unknown";
  }
}

bool TimeSyncMonitor::RateLimiter::Allow(SteadyTime now) {
  if (fired && now - last < std::chrono::nanoseconds(kWarnIntervalNs)) {
    ++suppressed;
    return false;
  }
  fired = true;
  last = now;
  return true;
}

void TimeSyncMonitor::Configure(TimeSyncPolicy policy, double max_offset_ms) {
  policy_.store(static_cast<uint8_t>(policy));
  if (!(max_offset_ms > 0.0) || !std::isfinite(max_offset_ms)) {
    max_offset_ms = kDefaultMaxOffsetMs;
  }
  max_offset_ns_.store(static_cast<int64_t>(max_offset_ms * 1e6));
}

TimeSyncPolicy TimeSyncMonitor::policy() const {
  return static_cast<TimeSyncPolicy>(policy_.load());
}

double TimeSyncMonitor::max_offset_ms() const {
  return static_cast<double>(max_offset_ns_.load()) / 1e6;
}

void TimeSyncMonitor::SetLogCallback(TimeSyncLogCallback cb) {
  std::lock_guard<std::mutex> lock(log_mutex_);
  log_cb_ = std::move(cb);
}

void TimeSyncMonitor::Log(TimeSyncLogLevel level, const std::string &message) {
  TimeSyncLogCallback cb;
  {
    std::lock_guard<std::mutex> lock(log_mutex_);
    cb = log_cb_;
  }
  if (cb) {
    cb(level, message);
    return;
  }
  if (level == TimeSyncLogLevel::kInfo) {
    std::cout << "[time sync] " << message << std::endl;
  } else {
    std::cerr << "[time sync] " << message << std::endl;
  }
}

bool TimeSyncMonitor::ShouldDrop(uint8_t time_type) const {
  return policy() == TimeSyncPolicy::kRequire && !IsSyncedTimeType(time_type);
}

void TimeSyncMonitor::OnPacket(uint32_t handle, Stream stream, uint8_t time_type,
                               uint64_t device_time_ns, int64_t host_rx_ns) {
  const SteadyTime now = std::chrono::steady_clock::now();
  const int64_t limit_ns = max_offset_ns_.load();
  const char *stream_name = stream == Stream::kImu ? "IMU" : "point";
  std::string offset_message;
  std::string backward_message;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    LidarState &s = lidars_[handle];
    s.has_packet = true;
    s.last_rx = now;
    s.last_time_type = time_type;
    ++s.window_packets;

    const int k = static_cast<int>(stream);
    if (!IsSyncedTimeType(time_type)) {
      // The device clock counts from power-on: nothing to compare.
      ++s.window_unsynced;
      ++s.unsynced_total;
      s.has_prev[k] = false;
      return;
    }

    // Device time minus host receive time. With a correctly configured PTP
    // master this is the (negative) transmission delay, a few ms at most.
    const int64_t offset_ns = static_cast<int64_t>(device_time_ns) - host_rx_ns;
    if (s.window_offsets.size() < kMaxWindowSamples) {
      s.window_offsets.push_back(offset_ns);
    }
    if (offset_ns > limit_ns || offset_ns < -limit_ns) {
      ++s.offset_warnings_total;
      const uint64_t suppressed = s.offset_warn.suppressed;
      if (s.offset_warn.Allow(now)) {
        s.offset_warn.suppressed = 0;
        offset_message = Format(
            "%s: device time (%s) differs from this PC's clock by %+.3f ms (limit %.1f ms)."
            " Timestamps are published unchanged.",
            LidarName(handle).c_str(), TimeTypeName(time_type), offset_ns / 1e6, limit_ns / 1e6) +
            OffsetHint(offset_ns) + SuppressedNote(suppressed);
      }
    }

    // The device clock must not run backwards within one stream.
    if (s.has_prev[k] && s.prev_time_type[k] == time_type &&
        device_time_ns < s.prev_device_time[k] &&
        s.prev_device_time[k] - device_time_ns >= static_cast<uint64_t>(kBackwardJumpNs)) {
      ++s.backward_total;
      const uint64_t suppressed = s.backward_warn.suppressed;
      if (s.backward_warn.Allow(now)) {
        s.backward_warn.suppressed = 0;
        backward_message = Format(
            "%s: device time of the %s stream went back by %.3f ms (%s). The PTP master clock was"
            " stepped; do not set the PC clock while the lidar is running.",
            LidarName(handle).c_str(), stream_name,
            static_cast<double>(s.prev_device_time[k] - device_time_ns) / 1e6,
            TimeTypeName(time_type)) +
            SuppressedNote(suppressed);
      }
    }
    s.has_prev[k] = true;
    s.prev_device_time[k] = device_time_ns;
    s.prev_time_type[k] = time_type;
  }
  if (!offset_message.empty()) {
    Log(TimeSyncLogLevel::kWarn, offset_message);
  }
  if (!backward_message.empty()) {
    Log(TimeSyncLogLevel::kWarn, backward_message);
  }
}

void TimeSyncMonitor::OnDropped(uint32_t handle, uint64_t packets) {
  std::lock_guard<std::mutex> lock(mutex_);
  lidars_[handle].dropped_packets_total += packets;
}

void TimeSyncMonitor::OnFirstPointPacket(uint32_t handle, uint8_t time_type) {
  if (IsSyncedTimeType(time_type)) {
    Log(TimeSyncLogLevel::kInfo,
        Format("%s: time sync detected (time_type %u, %s). Publishing device timestamps.",
               LidarName(handle).c_str(), static_cast<unsigned>(time_type),
               TimeTypeName(time_type)));
    return;
  }
  if (policy() == TimeSyncPolicy::kRequire) {
    Log(TimeSyncLogLevel::kWarn,
        Format("%s: not time-synced (time_type %u). Dropping IMU and point data until time sync"
               " is detected (time_sync_policy=require).",
               LidarName(handle).c_str(), static_cast<unsigned>(time_type)));
  } else {
    Log(TimeSyncLogLevel::kWarn,
        Format("%s: not time-synced (time_type %u). Publishing with the host receive time until"
               " time sync is detected (time_sync_policy=fallback).",
               LidarName(handle).c_str(), static_cast<unsigned>(time_type)));
  }
}

void TimeSyncMonitor::OnPointTimeTypeSwitch(uint32_t handle, uint8_t from, uint8_t to,
                                            size_t dropped_points) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    LidarState &s = lidars_[handle];
    ++s.switches_total;
    s.has_last_switch = true;
    s.last_switch = std::chrono::steady_clock::now();
    s.last_switch_from = from;
    s.last_switch_to = to;
    if (dropped_points > 0) {
      ++s.dropped_frames_total;
      s.dropped_points_total += dropped_points;
    }
  }

  const std::string dropped =
      dropped_points > 0
          ? Format("dropped the partial frame (%zu points)", dropped_points)
          : std::string("no partial frame to drop");
  if (IsSyncedTimeType(to) && !IsSyncedTimeType(from)) {
    Log(TimeSyncLogLevel::kInfo,
        Format("%s: time sync detected (time_type %u -> %u, %s); %s. Publishing device timestamps"
               " from the next frame.",
               LidarName(handle).c_str(), static_cast<unsigned>(from), static_cast<unsigned>(to),
               TimeTypeName(to), dropped.c_str()));
  } else if (!IsSyncedTimeType(to) && IsSyncedTimeType(from)) {
    Log(TimeSyncLogLevel::kWarn,
        Format("%s: time sync lost (time_type %u -> %u); %s. %s",
               LidarName(handle).c_str(), static_cast<unsigned>(from), static_cast<unsigned>(to),
               dropped.c_str(),
               policy() == TimeSyncPolicy::kRequire
                   ? "Dropping IMU and point data until time sync is back (time_sync_policy=require)."
                   : "Publishing with the host receive time until time sync is back"
                     " (time_sync_policy=fallback)."));
  } else {
    Log(TimeSyncLogLevel::kWarn,
        Format("%s: time source changed (time_type %u -> %u, %s -> %s); %s.",
               LidarName(handle).c_str(), static_cast<unsigned>(from), static_cast<unsigned>(to),
               TimeTypeName(from), TimeTypeName(to), dropped.c_str()));
  }
}

std::vector<TimeSyncStatus> TimeSyncMonitor::Report() {
  const SteadyTime now = std::chrono::steady_clock::now();
  const int64_t limit_ns = max_offset_ns_.load();
  const TimeSyncPolicy current_policy = policy();

  std::vector<TimeSyncStatus> result;
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto &entry : lidars_) {
    LidarState &s = entry.second;
    TimeSyncStatus st;
    st.handle = entry.first;
    st.time_type = s.last_time_type;
    st.seconds_since_last_packet = s.has_packet ? SecondsBetween(s.last_rx, now) : 1e9;
    st.packets = s.window_packets;
    st.unsynced_packets = s.window_unsynced;
    int64_t median_ns = 0;
    int64_t max_abs_ns = 0;
    if (!s.window_offsets.empty()) {
      std::vector<int64_t> &v = s.window_offsets;
      for (int64_t o : v) {
        max_abs_ns = std::max(max_abs_ns, o < 0 ? -o : o);
      }
      auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
      std::nth_element(v.begin(), mid, v.end());
      median_ns = *mid;
      st.has_offset = true;
      st.offset_median_ms = median_ns / 1e6;
      st.offset_max_abs_ms = max_abs_ns / 1e6;
    }
    st.unsynced_packets_total = s.unsynced_total;
    st.dropped_packets_total = s.dropped_packets_total;
    st.dropped_frames_total = s.dropped_frames_total;
    st.dropped_points_total = s.dropped_points_total;
    st.sync_switches_total = s.switches_total;
    st.has_last_switch = s.has_last_switch;
    st.seconds_since_last_switch = s.has_last_switch ? SecondsBetween(s.last_switch, now) : 0.0;
    st.last_switch_from = s.last_switch_from;
    st.last_switch_to = s.last_switch_to;
    st.offset_warnings_total = s.offset_warnings_total;
    st.backward_jumps_total = s.backward_total;

    if (st.seconds_since_last_packet > kNoPacketErrorSeconds) {
      st.level = TimeSyncLevel::kError;
      st.message = Format("no packets for %.1f s", st.seconds_since_last_packet);
    } else if (!IsSyncedTimeType(s.last_time_type)) {
      if (current_policy == TimeSyncPolicy::kRequire) {
        st.level = TimeSyncLevel::kError;
        st.message = "not time-synced: dropping IMU and point data (time_sync_policy=require)";
      } else {
        st.level = TimeSyncLevel::kWarn;
        st.message =
            "not time-synced: publishing with the host receive time (time_sync_policy=fallback)";
      }
    } else if (st.has_offset && max_abs_ns > limit_ns) {
      st.level = TimeSyncLevel::kWarn;
      st.message = Format("time-synced (%s) but device time differs from this PC's clock by up"
                          " to %.3f ms (limit %.1f ms)",
                          TimeTypeName(s.last_time_type), max_abs_ns / 1e6, limit_ns / 1e6);
      if (std::fabs(std::fabs(median_ns / 1e9) - kTaiUtcOffsetSeconds) < 0.5) {
        st.message += "; PTP master distributes TAI, run phc2sys with -O 0";
      }
    } else {
      st.level = TimeSyncLevel::kOk;
      st.message = st.has_offset
                       ? Format("time-synced (%s), offset median %+.3f ms",
                                TimeTypeName(s.last_time_type), st.offset_median_ms)
                       : Format("time-synced (%s)", TimeTypeName(s.last_time_type));
    }

    s.window_packets = 0;
    s.window_unsynced = 0;
    s.window_offsets.clear();
    result.push_back(std::move(st));
  }
  return result;
}

}  // namespace livox_ros
