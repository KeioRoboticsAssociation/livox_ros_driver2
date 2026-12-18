// Time sync test harness for livox_ros_driver2 (no ROS, no lidar needed).
//
// Feeds synthetic Mid-360 packets (96 Cartesian points per packet, 5 us point
// spacing, 200 Hz IMU) in real time into the driver's PubHandler and checks
// the frames and IMU samples that come out, for the scenarios of the PTP spec:
//
//   T1  PTP synced all the time
//   T2  no sync -> PTP in the middle of a frame
//   T3  PTP -> no sync in the middle of a frame
//   T4  time_sync_policy=require while not synced
//   T5  device clock 37 s ahead of the PC (PTP master distributing TAI)
//   T6  no sync, PC clock (CLOCK_REALTIME) stepped -1 s and +1 s
//   T7  device clock going back by 5 ms
//   T8  two lidars, one synced and one not
//
// Points and IMU samples carry a marker of the time_type of their packet (point
// x = 1 m / 2 m, IMU gyro_x = time_type), so a frame that mixes two time bases
// is detected directly. Build and run with run.sh.

#include <dlfcn.h>
#include <time.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "comm/pub_handler.h"

// ---- fake CLOCK_REALTIME steps ----------------------------------------------
static std::atomic<int64_t> g_realtime_offset_ns{0};
extern "C" int clock_gettime(clockid_t clk, struct timespec *tp) {
  using fn_t = int (*)(clockid_t, struct timespec *);
  static fn_t real = (fn_t)dlsym(RTLD_NEXT, "clock_gettime");
  int r = real(clk, tp);
  if (r == 0 && clk == CLOCK_REALTIME) {
    int64_t ns = (int64_t)tp->tv_sec * 1000000000LL + tp->tv_nsec + g_realtime_offset_ns.load();
    tp->tv_sec = ns / 1000000000LL;
    tp->tv_nsec = ns % 1000000000LL;
  }
  return r;
}

// ---- SDK stubs ----------------------------------------------------------------
static LivoxLidarPointCloudObserver g_observer = nullptr;
static void *g_observer_data = nullptr;
uint16_t LivoxLidarAddPointCloudObserver(LivoxLidarPointCloudObserver cb, void *client_data) {
  g_observer = cb;
  g_observer_data = client_data;
  return 1;
}
void LivoxLidarRemovePointCloudObserver(uint16_t) {}

using namespace livox_ros;

static const uint32_t kLidarA = 0x9701a8c0;  // 192.168.1.151
static const uint32_t kLidarB = 0x9801a8c0;  // 192.168.1.152
static const uint64_t kPointIntervalNs = 5000;
static const uint64_t kPacketNs = 96 * kPointIntervalNs;  // 480 us
static const uint64_t kImuNs = 5000000;                    // 200 Hz

static uint64_t MonoNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch()).count();
}
static int64_t TrueRealtimeNs() {  // CLOCK_REALTIME without the injected steps
  struct timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec - g_realtime_offset_ns.load();
}

// ---- captured output ------------------------------------------------------------
struct FrameRec {
  uint32_t handle;
  uint32_t n;
  uint64_t first, last;
  uint64_t mono;
  int marker;      // 0 = no sync, 1 = synced, -1 = mixed
  bool on_grid;    // synced: consecutive points 5 us apart within each packet run
  bool aligned;    // last point on a 100 ms boundary of its clock (device-time framing)
};
struct ImuRec {
  uint32_t handle;
  uint64_t stamp;
  uint64_t mono;
  int marker;
};
struct LogRec {
  TimeSyncLogLevel level;
  std::string text;
};
static std::mutex g_mu;
static std::vector<FrameRec> g_frames;
static std::vector<ImuRec> g_imu;
static std::vector<LogRec> g_logs;
static std::vector<std::vector<TimeSyncStatus>> g_reports;

static void OnFrame(PointFrame *frame, void *) {
  std::lock_guard<std::mutex> l(g_mu);
  const uint64_t now = MonoNs();
  for (int k = 0; k < frame->lidar_num; ++k) {
    PointPacket &pp = frame->lidar_point[k];
    FrameRec r{};
    r.handle = pp.handle;
    r.n = pp.points_num;
    r.first = pp.points[0].offset_time;
    r.last = pp.points[pp.points_num - 1].offset_time;
    r.mono = now;
    bool has0 = false, has1 = false;
    r.on_grid = true;
    for (uint32_t i = 0; i < pp.points_num; ++i) {
      if (pp.points[i].x < 1.5f) has0 = true; else has1 = true;
      if (i && (i % 96) != 0 && pp.points[i].offset_time != pp.points[i - 1].offset_time + kPointIntervalNs) {
        r.on_grid = false;
      }
    }
    r.marker = (has0 && has1) ? -1 : (has1 ? 1 : 0);
    r.aligned = (r.last / 1000000ULL) % 100 == 0;
    g_frames.push_back(r);
  }
}
static void OnImu(ImuData *imu, void *) {
  std::lock_guard<std::mutex> l(g_mu);
  g_imu.push_back({imu->handle, imu->time_stamp, MonoNs(), (int)imu->gyro_x});
}

static std::vector<uint8_t> MakePointPacket(uint8_t time_type, uint64_t dev_ts, uint32_t seq) {
  const uint16_t dot = 96;
  const size_t hdr = sizeof(LivoxLidarEthernetPacket) - 1;
  std::vector<uint8_t> buf(hdr + dot * sizeof(LivoxLidarCartesianHighRawPoint));
  auto *p = reinterpret_cast<LivoxLidarEthernetPacket *>(buf.data());
  p->version = 0;
  p->length = (uint16_t)buf.size();
  p->time_interval = 4800;  // 0.1 us units -> 480 us / packet -> 5 us / point
  p->dot_num = dot;
  p->udp_cnt = (uint16_t)seq;
  p->data_type = kLivoxLidarCartesianCoordinateHighData;
  p->time_type = time_type;
  memcpy(p->timestamp, &dev_ts, 8);
  auto *pts = reinterpret_cast<LivoxLidarCartesianHighRawPoint *>(p->data);
  for (int i = 0; i < dot; ++i) {
    pts[i].x = time_type == 0 ? 1000 : 2000;  // marker: 1 m = no sync, 2 m = synced
    pts[i].y = -500 + i;
    pts[i].z = 200;
    pts[i].reflectivity = 10;
    pts[i].tag = 0;
  }
  return buf;
}
static std::vector<uint8_t> MakeImuPacket(uint8_t time_type, uint64_t dev_ts) {
  const size_t hdr = sizeof(LivoxLidarEthernetPacket) - 1;
  std::vector<uint8_t> buf(hdr + sizeof(LivoxLidarImuRawPoint));
  auto *p = reinterpret_cast<LivoxLidarEthernetPacket *>(buf.data());
  p->length = (uint16_t)buf.size();
  p->dot_num = 1;
  p->data_type = kLivoxLidarImuData;
  p->time_type = time_type;
  memcpy(p->timestamp, &dev_ts, 8);
  LivoxLidarImuRawPoint imu{(float)time_type, 0.0f, 0.0f, 0.0f, 0.0f, -1.0f};
  memcpy(p->data, &imu, sizeof(imu));
  return buf;
}

// ---- scenario driver -------------------------------------------------------------
struct LidarFeed {
  uint32_t handle;
  // time_type for the packet sent at elapsed time t (seconds).
  std::function<uint8_t(double)> time_type;
  // device clock offset from the true PC clock (ns) at elapsed time t.
  std::function<int64_t(double)> device_offset_ns;
};

struct RunResult {
  uint64_t start_mono;
  std::vector<uint64_t> imu_sent_stamps[2];  // synced IMU device stamps sent, per lidar index
};

// Sends packets in real time for `seconds`. `on_tick(t)` runs every loop.
static RunResult Feed(const std::vector<LidarFeed> &lidars, double seconds,
                      const std::function<void(double)> &on_tick) {
  RunResult res;
  res.start_mono = MonoNs();
  const int64_t real0 = TrueRealtimeNs();
  const uint64_t boot_ns = 12000000000ULL;  // unsynced device clock: time since power-on
  uint64_t next_pkt = 0, next_imu = 0;  // elapsed ns
  uint32_t seq = 0;
  double next_report = 1.0;
  while (true) {
    const uint64_t el = MonoNs() - res.start_mono;
    const double t = el / 1e9;
    if (t > seconds) break;
    on_tick(t);
    if (t >= next_report) {
      auto rep = pub_handler().time_sync_monitor().Report();
      std::lock_guard<std::mutex> l(g_mu);
      g_reports.push_back(rep);
      next_report += 1.0;
    }
    while (next_imu <= el) {
      for (size_t k = 0; k < lidars.size(); ++k) {
        const uint8_t tt = lidars[k].time_type(next_imu / 1e9);
        const uint64_t dev = tt ? (uint64_t)(real0 + (int64_t)next_imu + lidars[k].device_offset_ns(next_imu / 1e9))
                                : boot_ns + next_imu;
        auto b = MakeImuPacket(tt, dev);
        g_observer(lidars[k].handle, 9, reinterpret_cast<LivoxLidarEthernetPacket *>(b.data()), g_observer_data);
        if (tt) res.imu_sent_stamps[k].push_back(dev);
      }
      next_imu += kImuNs;
    }
    while (next_pkt <= el) {
      for (size_t k = 0; k < lidars.size(); ++k) {
        const uint8_t tt = lidars[k].time_type(next_pkt / 1e9);
        const uint64_t dev = tt ? (uint64_t)(real0 + (int64_t)next_pkt + lidars[k].device_offset_ns(next_pkt / 1e9))
                                : boot_ns + next_pkt;
        auto b = MakePointPacket(tt, dev, seq);
        g_observer(lidars[k].handle, 9, reinterpret_cast<LivoxLidarEthernetPacket *>(b.data()), g_observer_data);
      }
      ++seq;
      next_pkt += kPacketNs;
    }
    std::this_thread::sleep_for(std::chrono::microseconds(50));
  }
  return res;
}

// ---- checks -------------------------------------------------------------------------
static int g_fail = 0;
static void Check(bool ok, const char *what, const std::string &detail = "") {
  printf("  [%s] %s%s%s\n", ok ? "PASS" : "FAIL", what, detail.empty() ? "" : ": ", detail.c_str());
  if (!ok) ++g_fail;
}
static std::string Fmt(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static std::string Fmt(const char *fmt, ...) {
  char buf[512];
  va_list a;
  va_start(a, fmt);
  vsnprintf(buf, sizeof(buf), fmt, a);
  va_end(a);
  return buf;
}

struct FrameStats {
  size_t frames = 0, mixed = 0, synced = 0, unsynced = 0, off_grid = 0, unaligned = 0;
  uint64_t max_gap_ns = 0;
};
static FrameStats StatsFor(uint32_t handle, uint64_t from_mono = 0, uint64_t to_mono = UINT64_MAX) {
  FrameStats s;
  uint64_t prev = 0;
  for (auto &f : g_frames) {
    if (f.handle != handle || f.mono < from_mono || f.mono >= to_mono) continue;
    ++s.frames;
    if (f.marker < 0) ++s.mixed;
    if (f.marker == 1) { ++s.synced; if (!f.on_grid) ++s.off_grid; if (!f.aligned) ++s.unaligned; }
    if (f.marker == 0) ++s.unsynced;
    if (prev) s.max_gap_ns = std::max(s.max_gap_ns, f.mono - prev);
    prev = f.mono;
  }
  return s;
}
static size_t CountLogs(TimeSyncLogLevel level, const char *needle) {
  size_t n = 0;
  for (auto &l : g_logs) n += (l.level == level && l.text.find(needle) != std::string::npos);
  return n;
}
static uint64_t MaxImuGap(uint32_t handle) {
  uint64_t prev = 0, gap = 0;
  for (auto &i : g_imu) {
    if (i.handle != handle) continue;
    if (prev) gap = std::max(gap, i.mono - prev);
    prev = i.mono;
  }
  return gap;
}
static const TimeSyncStatus *LastStatus(uint32_t handle) {
  for (auto it = g_reports.rbegin(); it != g_reports.rend(); ++it)
    for (auto &s : *it)
      if (s.handle == handle) return &s;
  return nullptr;
}
static TimeSyncStatus FinalStatus(uint32_t handle) {
  for (auto &s : pub_handler().time_sync_monitor().Report())
    if (s.handle == handle) return s;
  return TimeSyncStatus{};
}
static void PrintLogs() {
  for (auto &l : g_logs)
    printf("    log %s: %s\n", l.level == TimeSyncLogLevel::kInfo ? "INFO" : l.level == TimeSyncLogLevel::kWarn ? "WARN" : "ERROR",
           l.text.c_str());
}

static auto Const(uint8_t tt) { return [tt](double) { return tt; }; }
static auto Zero() { return [](double) { return (int64_t)0; }; }
static void Noop(double) {}

int main(int argc, char **argv) {
  const std::string sc = argc > 1 ? argv[1] : "T1";
  const bool verbose = argc > 2 && std::string(argv[2]) == "-v";
  pub_handler().time_sync_monitor().SetLogCallback([](TimeSyncLogLevel lv, const std::string &m) {
    std::lock_guard<std::mutex> l(g_mu);
    g_logs.push_back({lv, m});
  });
  if (sc == "T4") pub_handler().time_sync_monitor().Configure(TimeSyncPolicy::kRequire, 50.0);
  pub_handler().SetPointCloudsCallback(OnFrame, nullptr);
  pub_handler().SetImuDataCallback(OnImu, nullptr);
  pub_handler().SetPointCloudConfig(10.0);  // 10 Hz frames
  if (!g_observer) { printf("observer not registered\n"); return 1; }

  printf("%s\n", sc.c_str());
  RunResult rr;
  if (sc == "T1") {
    rr = Feed({{kLidarA, Const(1), Zero()}}, 3.0, Noop);
  } else if (sc == "T2") {
    rr = Feed({{kLidarA, [](double t) { return (uint8_t)(t < 1.55 ? 0 : 1); }, Zero()}}, 3.2, Noop);
  } else if (sc == "T3") {
    rr = Feed({{kLidarA, [](double t) { return (uint8_t)(t < 1.55 ? 1 : 0); }, Zero()}}, 3.2, Noop);
  } else if (sc == "T4") {
    rr = Feed({{kLidarA, [](double t) { return (uint8_t)(t < 1.5 ? 0 : 1); }, Zero()}}, 3.0, Noop);
  } else if (sc == "T5") {
    rr = Feed({{kLidarA, Const(1), [](double) { return (int64_t)37000000000LL; }}}, 3.0, Noop);
  } else if (sc == "T6") {
    bool back = false, fwd = false;
    rr = Feed({{kLidarA, Const(0), Zero()}}, 4.5, [&](double t) {
      if (!back && t > 1.5) { g_realtime_offset_ns -= 1000000000LL; back = true; }
      if (!fwd && t > 3.0) { g_realtime_offset_ns += 1000000000LL; fwd = true; }
    });
  } else if (sc == "T7") {
    rr = Feed({{kLidarA, Const(1), [](double t) { return (int64_t)(t < 1.0 ? 0 : -5000000); }}}, 2.5, Noop);
  } else if (sc == "T8") {
    // Lidar A's clock 23.4 ms ahead (within the limit) so that framing on the
    // host clock would not line up with its device-time boundaries.
    rr = Feed({{kLidarA, Const(1), [](double) { return (int64_t)23400000; }}, {kLidarB, Const(0), Zero()}}, 3.0, Noop);
  } else {
    printf("unknown scenario %s\n", sc.c_str());
    return 2;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  // Let the "no packets" check fire, then stop.
  std::this_thread::sleep_for(std::chrono::milliseconds(1200));
  const TimeSyncStatus final_a = FinalStatus(kLidarA);
  pub_handler().Uninit();

  std::lock_guard<std::mutex> l(g_mu);
  const uint64_t s0 = rr.start_mono;
  auto at = [s0](double t) { return s0 + (uint64_t)(t * 1e9); };
  const FrameStats all = StatsFor(kLidarA);
  if (verbose) PrintLogs();

  if (sc == "T1") {
    size_t imu_ok = 0;
    std::vector<uint64_t> got;
    for (auto &i : g_imu) got.push_back(i.stamp);
    for (size_t i = 0; i < got.size() && i < rr.imu_sent_stamps[0].size(); ++i) imu_ok += got[i] == rr.imu_sent_stamps[0][i];
    Check(imu_ok == rr.imu_sent_stamps[0].size() && got.size() == rr.imu_sent_stamps[0].size(),
          "IMU stamps equal the device time", Fmt("%zu/%zu", imu_ok, rr.imu_sent_stamps[0].size()));
    Check(all.frames >= 27 && all.mixed == 0 && all.unsynced == 0 && all.off_grid == 0 && all.unaligned == 0,
          "point frames cut on device-time 100 ms boundaries, no mixing",
          Fmt("frames %zu, mixed %zu, off-grid %zu, unaligned %zu", all.frames, all.mixed, all.off_grid,
              all.unaligned));
    Check(CountLogs(TimeSyncLogLevel::kInfo, "time sync detected") == 1 && CountLogs(TimeSyncLogLevel::kWarn, "") == 0,
          "one INFO 'time sync detected', no WARN");
    const TimeSyncStatus *st = LastStatus(kLidarA);
    Check(st && st->level == TimeSyncLevel::kOk, "diagnostics OK while synced", st ? st->message : "no report");
    Check(st && st->has_offset && std::fabs(st->offset_median_ms) < 5.0, "offset median within a few ms",
          st ? Fmt("%.3f ms", st->offset_median_ms) : "");
  } else if (sc == "T2" || sc == "T3") {
    const bool to_sync = sc == "T2";
    Check(all.mixed == 0, "no frame mixes the two time bases", Fmt("frames %zu, mixed %zu", all.frames, all.mixed));
    Check(final_a.dropped_frames_total == 1, "exactly one partial frame dropped",
          Fmt("%" PRIu64 " (%" PRIu64 " points)", final_a.dropped_frames_total, final_a.dropped_points_total));
    Check(final_a.sync_switches_total == 1, "one time_type switch counted");
    const FrameStats before = StatsFor(kLidarA, 0, at(1.5)), after = StatsFor(kLidarA, at(1.9));
    Check((to_sync ? before.unsynced : before.synced) >= 13 && (to_sync ? after.synced : after.unsynced) >= 10,
          "frames continue on the new time base",
          Fmt("before %zu frames, after %zu frames", before.frames, after.frames));
    Check(to_sync ? (after.off_grid == 0 && after.unaligned == 0) : true,
          "synced frames on the device grid and boundaries");
    Check(MaxImuGap(kLidarA) < 20000000ULL, "IMU keeps flowing", Fmt("largest gap %.1f ms", MaxImuGap(kLidarA) / 1e6));
    const uint64_t gap = StatsFor(kLidarA).max_gap_ns;
    Check(gap <= 300000000ULL, "frame gap across the switch <= 3 intervals", Fmt("%.0f ms", gap / 1e6));
    Check(to_sync ? CountLogs(TimeSyncLogLevel::kInfo, "time sync detected (time_type 0 -> 1") == 1
                  : CountLogs(TimeSyncLogLevel::kWarn, "time sync lost (time_type 1 -> 0") == 1,
          to_sync ? "INFO 'time sync detected' logged" : "WARN 'time sync lost' logged");
    const TimeSyncStatus *st = LastStatus(kLidarA);
    Check(st && st->level == (to_sync ? TimeSyncLevel::kOk : TimeSyncLevel::kWarn),
          "diagnostics level after the switch", st ? st->message : "no report");
  } else if (sc == "T4") {
    size_t imu_before = 0, imu_unsynced = 0;
    for (auto &i : g_imu) { imu_before += i.mono < at(1.5); imu_unsynced += i.marker == 0; }
    const FrameStats before = StatsFor(kLidarA, 0, at(1.5)), after = StatsFor(kLidarA, at(1.5));
    Check(before.frames == 0 && imu_before == 0 && imu_unsynced == 0 && all.unsynced == 0,
          "nothing published before sync", Fmt("frames %zu, imu %zu", before.frames, imu_before));
    Check(after.synced >= 10 && g_imu.size() >= 250, "published after sync",
          Fmt("frames %zu, imu %zu", after.synced, g_imu.size()));
    Check(final_a.dropped_packets_total > 3000, "dropped packets counted", Fmt("%" PRIu64, final_a.dropped_packets_total));
    Check(!g_reports.empty() && !g_reports[0].empty() && g_reports[0][0].level == TimeSyncLevel::kError,
          "diagnostics ERROR while not synced", g_reports.empty() || g_reports[0].empty() ? "" : g_reports[0][0].message);
    Check(CountLogs(TimeSyncLogLevel::kWarn, "time_sync_policy=require") == 1, "WARN at start names require policy");
  } else if (sc == "T5") {
    size_t imu_ok = 0;
    for (size_t i = 0; i < g_imu.size() && i < rr.imu_sent_stamps[0].size(); ++i) imu_ok += g_imu[i].stamp == rr.imu_sent_stamps[0][i];
    Check(imu_ok == rr.imu_sent_stamps[0].size(), "timestamps published unchanged (+37 s)");
    Check(all.frames >= 27 && all.off_grid == 0, "frames keep the device time", Fmt("frames %zu", all.frames));
    Check(CountLogs(TimeSyncLogLevel::kWarn, "TAI") == 1, "one WARN with the TAI hint in 3 s (5 s rate limit)",
          Fmt("%zu", CountLogs(TimeSyncLogLevel::kWarn, "TAI")));
    const TimeSyncStatus *st = LastStatus(kLidarA);
    Check(st && st->level == TimeSyncLevel::kWarn && st->message.find("TAI") != std::string::npos,
          "diagnostics WARN mentions TAI", st ? st->message : "");
  } else if (sc == "T6") {
    printf("  window  frames  pts/frame  imu\n");
    bool ok = true;
    for (int w = 0; w < 8; ++w) {
      size_t nf = 0, np = 0, ni = 0;
      for (auto &f : g_frames) if (f.mono >= at(w * 0.5 + 0.2) && f.mono < at(w * 0.5 + 0.7)) { ++nf; np += f.n; }
      for (auto &i : g_imu) if (i.mono >= at(w * 0.5 + 0.2) && i.mono < at(w * 0.5 + 0.7)) ++ni;
      printf("  %.1f-%.1fs  %5zu  %9.0f  %4zu\n", w * 0.5 + 0.2, w * 0.5 + 0.7, nf, nf ? (double)np / nf : 0.0, ni);
      ok = ok && nf >= 4 && nf <= 6;
    }
    Check(ok, "4-6 frames in every 0.5 s window despite the clock steps");
    Check(all.max_gap_ns <= 150000000ULL, "largest gap between frames <= 150 ms", Fmt("%.0f ms", all.max_gap_ns / 1e6));
    Check(all.mixed == 0 && all.synced == 0, "all frames on host time");
  } else if (sc == "T7") {
    Check(CountLogs(TimeSyncLogLevel::kWarn, "went back by") >= 1, "WARN on device time going back",
          Fmt("%zu", CountLogs(TimeSyncLogLevel::kWarn, "went back by")));
    Check(final_a.backward_jumps_total >= 1, "backward jump counted", Fmt("%" PRIu64, final_a.backward_jumps_total));
    Check(all.frames >= 20 && all.mixed == 0, "frames continue", Fmt("frames %zu", all.frames));
  } else if (sc == "T8") {
    const FrameStats a = StatsFor(kLidarA), b = StatsFor(kLidarB);
    Check(a.frames >= 27 && a.synced == a.frames && a.off_grid == 0 && a.unaligned == 0,
          "synced lidar framed on its device-time boundaries", Fmt("frames %zu, unaligned %zu", a.frames, a.unaligned));
    Check(b.frames >= 27 && b.unsynced == b.frames, "unsynced lidar framed on host time", Fmt("frames %zu", b.frames));
    Check(a.max_gap_ns <= 150000000ULL && b.max_gap_ns <= 150000000ULL, "both at 10 Hz",
          Fmt("max gaps %.0f / %.0f ms", a.max_gap_ns / 1e6, b.max_gap_ns / 1e6));
  }
  Check(final_a.level == TimeSyncLevel::kError && final_a.message.find("no packets") != std::string::npos,
        "diagnostics ERROR after 1 s without packets", final_a.message);
  printf("%s: %s\n", sc.c_str(), g_fail ? "FAIL" : "PASS");
  return g_fail ? 1 : 0;
}
