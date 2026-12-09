// pi/slam/recording_info.hpp: what a roverslam recording holds, for `slam-info DIR` and the tests.
// Reads the recording with RecordingReader (pi/vision/recording.hpp) and the payloads of
// pi/slam/messages.hpp; may allocate (it is a host tool).
#ifndef ROVER_SLAM_RECORDING_INFO_HPP
#define ROVER_SLAM_RECORDING_INFO_HPP

#include <sys/stat.h>

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "../vision/recording.hpp"
#include "messages.hpp"

namespace rover {
namespace slam {

// A run of times: how many, from when to when, the largest step, and how many steps were over twice
// the mean step.
struct TimeSeries {
  std::uint64_t count = 0;
  std::int64_t first_ns = 0;
  std::int64_t last_ns = 0;
  std::int64_t max_gap_ns = 0;

  // Times come in boot-clock order (RecordingReader merges and sorts them).
  void note(std::int64_t t) {
    if (count == 0) {
      first_ns = t;
    } else if (t - last_ns > max_gap_ns) {
      max_gap_ns = t - last_ns;
    }
    last_ns = t;
    ++count;
    times.push_back(t);
  }

  double rate_hz() const {
    return count > 1 && last_ns > first_ns ? static_cast<double>(count - 1) / (static_cast<double>(last_ns - first_ns) / 1e9) : 0.0;
  }

  // Steps over twice the mean step.
  std::uint64_t long_gaps() const {
    if (count < 2 || last_ns <= first_ns) return 0;
    const double mean = static_cast<double>(last_ns - first_ns) / static_cast<double>(count - 1);
    std::uint64_t n = 0;
    for (std::size_t i = 1; i < times.size(); ++i) {
      if (static_cast<double>(times[i] - times[i - 1]) > 2.0 * mean) ++n;
    }
    return n;
  }

  std::vector<std::int64_t> times;
};

struct ImuSeries {
  TimeSeries t;
  std::uint64_t lost = 0;        // by the report's sequence number, within a stretch between restarts
  bool have_seq = false;
  std::uint8_t last_seq = 0;
};

constexpr int kInfoImuReports = 3;  // 0x08 game rotation vector, 0x02 gyroscope, 0x01 accelerometer

struct RecordingInfo {
  std::string dir;
  TimeSeries frames;
  std::uint64_t frame_bytes = 0;
  ImuSeries imu[kInfoImuReports];
  std::uint64_t imu_other = 0;       // samples of any other report
  std::uint64_t imu_restart_events = 0;
  std::uint64_t imu_unsolicited_restarts = 0;
  std::uint64_t imu_re_enable_events = 0;  // events of cause 3
  std::uint64_t imu_re_enables = 0;        // the reader's count in the last of them
  TimeSeries state, intent, bus_event, control;
  std::uint64_t stream_connects = 0, stream_disconnects = 0, stream_refused = 0, stream_parts_dropped = 0;
  std::uint64_t unknown_events = 0;
  std::uint64_t truncated = 0;
  std::uint64_t file_bytes = 0;       // frames.bin + frames.idx + events.bin + meta.txt
  std::int64_t first_ns = 0, last_ns = 0;  // over everything in it
  bool any = false;
  std::vector<std::pair<std::string, std::string>> meta;  // the keys slam-info shows
};

inline const char* imu_name(int slot) {
  switch (slot) {
    case 0: return "game_rv";
    case 1: return "gyro";
    default: return "accel";
  }
}

inline int imu_slot(std::uint8_t report_id) {
  switch (report_id) {
    case 0x08: return 0;
    case 0x02: return 1;
    case 0x01: return 2;
    default: return -1;
  }
}

inline std::uint64_t file_size(const std::string& path) {
  struct stat st;
  return ::stat(path.c_str(), &st) == 0 ? static_cast<std::uint64_t>(st.st_size) : 0;
}

// Reads the whole recording. False, with err, when it cannot be opened.
inline bool analyze_recording(const std::string& dir, RecordingInfo* info, std::string* err) {
  RecordingReader rd;
  if (!rd.open(dir, *err)) return false;
  *info = RecordingInfo();
  info->dir = dir;
  Item it;
  const auto span = [&](std::int64_t t) {
    if (!info->any) {
      info->first_ns = info->last_ns = t;
      info->any = true;
    }
    if (t < info->first_ns) info->first_ns = t;
    if (t > info->last_ns) info->last_ns = t;
  };
  while (rd.next(it)) {
    span(it.boot_ns);
    if (it.is_frame) {
      info->frames.note(it.boot_ns);
      info->frame_bytes += it.size;
      continue;
    }
    switch (it.kind) {
      case kEvState: info->state.note(it.boot_ns); break;
      case kEvIntent: info->intent.note(it.boot_ns); break;
      case kEvBusEvent: info->bus_event.note(it.boot_ns); break;
      case kEvControl: info->control.note(it.boot_ns); break;
      case kEvImu: {
        ImuMsg m;
        if (!decode_imu(it.boot_ns, it.data, it.size, &m)) {
          ++info->unknown_events;
          break;
        }
        const int slot = imu_slot(m.report_id);
        if (slot < 0) {
          ++info->imu_other;
          break;
        }
        ImuSeries& s = info->imu[slot];
        s.t.note(it.boot_ns);
        if (s.have_seq) s.lost += static_cast<std::uint8_t>(m.sequence - static_cast<std::uint8_t>(s.last_seq + 1));
        s.have_seq = true;
        s.last_seq = m.sequence;
        break;
      }
      case kEvImuRestart:
        if (it.size >= 3 && it.data[0] == 3) {  // a Set Feature sent again: the count so far is in the event
          ++info->imu_re_enable_events;
          info->imu_re_enables = wire::get16(it.data + 1);
          break;
        }
        ++info->imu_restart_events;
        if (it.size >= 1 && it.data[0] == 2) ++info->imu_unsolicited_restarts;
        for (ImuSeries& s : info->imu) s.have_seq = false;  // the sequence starts over after a restart
        break;
      case kEvTof: break;  // a time-of-flight frame (rover-bot#143): not counted here
      case kEvStream:
        if (it.size == kStreamPayload) {
          switch (it.data[0]) {
            case 1: ++info->stream_connects; break;
            case 2: ++info->stream_disconnects; break;
            case 3: ++info->stream_refused; break;
            case 4: info->stream_parts_dropped += wire::get32(it.data + 4); break;
            default: ++info->unknown_events; break;
          }
        }
        break;
      default:
        ++info->unknown_events;
        break;
    }
  }
  info->truncated = rd.truncated();
  info->file_bytes = file_size(dir + "/frames.bin") + file_size(dir + "/frames.idx") + file_size(dir + "/events.bin") +
                     file_size(dir + "/meta.txt");
  for (const char* k : {"roverslam", "host", "started_wall_ns", "stream_url", "imu_status", "bus", "bus_status", "frames_dropped_recorder_queue",
                        "frames_dropped_core_queue", "queue_high_water_recorder_frames", "recorder_failed", "decode_mean_ms"}) {
    const std::string v = rd.meta(k);
    if (!v.empty()) info->meta.emplace_back(k, v);
  }
  return true;
}

inline void print_series(std::FILE* out, const char* name, const TimeSeries& t) {
  if (t.count == 0) {
    std::fprintf(out, "  %-10s none\n", name);
    return;
  }
  std::fprintf(out, "  %-10s %llu, %.2f /s, largest gap %.1f ms, %llu gaps over twice the mean\n", name,
               static_cast<unsigned long long>(t.count), t.rate_hz(), static_cast<double>(t.max_gap_ns) / 1e6,
               static_cast<unsigned long long>(t.long_gaps()));
}

inline void print_info(std::FILE* out, const RecordingInfo& r) {
  const double dur = r.any ? static_cast<double>(r.last_ns - r.first_ns) / 1e9 : 0.0;
  std::fprintf(out, "%s\n", r.dir.c_str());
  for (const auto& kv : r.meta) std::fprintf(out, "  meta %s = %s\n", kv.first.c_str(), kv.second.c_str());
  std::fprintf(out, "  duration   %.2f s (first to last item), %.1f MB, %.1f MB a minute\n", dur,
               static_cast<double>(r.file_bytes) / 1e6, dur > 0 ? static_cast<double>(r.file_bytes) / 1e6 / (dur / 60.0) : 0.0);
  print_series(out, "frames", r.frames);
  if (r.frames.count > 0) {
    std::fprintf(out, "             %.1f KB a frame on average\n", static_cast<double>(r.frame_bytes) / 1e3 / static_cast<double>(r.frames.count));
  }
  for (int k = 0; k < kInfoImuReports; ++k) {
    print_series(out, imu_name(k), r.imu[k].t);
    if (r.imu[k].t.count > 0) {
      std::fprintf(out, "             lost by sequence number %llu\n", static_cast<unsigned long long>(r.imu[k].lost));
    }
  }
  if (r.imu_other != 0) std::fprintf(out, "  imu other  %llu samples of other reports\n", static_cast<unsigned long long>(r.imu_other));
  std::fprintf(out, "  imu restarts %llu (%llu by the hub itself)\n", static_cast<unsigned long long>(r.imu_restart_events),
               static_cast<unsigned long long>(r.imu_unsolicited_restarts));
  std::fprintf(out, "  imu re-enables %llu (Set Features sent again; %llu events)\n", static_cast<unsigned long long>(r.imu_re_enables),
               static_cast<unsigned long long>(r.imu_re_enable_events));
  print_series(out, "state", r.state);
  print_series(out, "commands", r.intent);
  print_series(out, "bus events", r.bus_event);
  print_series(out, "control", r.control);
  std::fprintf(out, "  stream     %llu connects, %llu disconnects, %llu refused, %llu parts dropped\n",
               static_cast<unsigned long long>(r.stream_connects), static_cast<unsigned long long>(r.stream_disconnects),
               static_cast<unsigned long long>(r.stream_refused), static_cast<unsigned long long>(r.stream_parts_dropped));
  if (r.unknown_events != 0) std::fprintf(out, "  %llu events of a kind this tool does not know\n", static_cast<unsigned long long>(r.unknown_events));
  if (r.truncated != 0) std::fprintf(out, "  %llu records cut short (the writer died); ignored\n", static_cast<unsigned long long>(r.truncated));
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_RECORDING_INFO_HPP
