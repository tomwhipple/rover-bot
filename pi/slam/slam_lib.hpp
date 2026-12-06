// pi/slam/slam_lib.hpp: roverslam's library. It has no bus, camera, clock or file in it: its inputs are
// frames, IMU samples and bus messages, each with its time in ns on the boot clock, and its outputs
// are structs. The service feeds it live data, the replay tool will feed it a recording, and the
// tests feed it what they build: the same code in all three.
//
// For now it only checks what it is fed: per input, how many, the first and last time, the largest
// gap between consecutive times, and how many times went backwards. The estimator comes later
// (rover-bot#42) and fills the same Report. Allocates nothing; no input is retained past the call.
#ifndef ROVER_SLAM_SLAM_LIB_HPP
#define ROVER_SLAM_SLAM_LIB_HPP

#include <cstddef>
#include <cstdint>

namespace rover {
namespace slam {

// ---- inputs ----

struct FrameIn {
  std::int64_t t_ns = 0;            // the exposure start, boot clock
  std::uint64_t index = 0;          // the stream's own count of frames
  const unsigned char* grey = nullptr;  // width x height, one byte a pixel, rows packed
  int width = 0;
  int height = 0;
};

struct ImuIn {
  std::int64_t t_ns = 0;      // the sample's time, boot clock
  std::uint8_t report_id = 0; // 0x01 accelerometer, 0x02 gyroscope, 0x08 game rotation vector
  std::uint8_t accuracy = 0;
  std::uint8_t sequence = 0;
  std::uint8_t count = 0;
  float v[4] = {0, 0, 0, 0};  // SI units; the quaternion is i, j, k, real
};

// The IMU hub restarted: the reports stop for a while and the heading reference is lost.
struct ImuRestartIn {
  std::int64_t t_ns = 0;
  std::uint8_t cause = 0;  // 1 the reader started over, 2 the hub restarted by itself
};

// A bus message (robo_v1.proto, serialised) as it arrived.
struct BusIn {
  std::int64_t t_ns = 0;      // when it arrived, boot clock
  std::uint16_t kind = 0;     // an EventKind
  const unsigned char* bytes = nullptr;
  std::size_t len = 0;
};

// ---- outputs ----

// What one input looked like: its count and its times.
struct StreamCheck {
  std::uint64_t count = 0;
  std::int64_t first_ns = 0;
  std::int64_t last_ns = 0;
  std::int64_t max_gap_ns = 0;   // the largest step forward between consecutive times
  std::int64_t min_gap_ns = 0;   // the smallest, over the steps that went forward
  std::uint64_t backwards = 0;   // times earlier than the one before
  std::uint64_t repeats = 0;     // times equal to the one before

  void note(std::int64_t t_ns) {
    if (count == 0) {
      first_ns = t_ns;
    } else {
      const std::int64_t gap = t_ns - last_ns;
      if (gap < 0) {
        ++backwards;
      } else if (gap == 0) {
        ++repeats;
      } else {
        if (gap > max_gap_ns) max_gap_ns = gap;
        if (min_gap_ns == 0 || gap < min_gap_ns) min_gap_ns = gap;
      }
    }
    ++count;
    if (count == 1 || t_ns > last_ns) last_ns = t_ns;  // the latest time seen, so one backwards step is counted once
  }
};

constexpr int kImuStreams = 4;  // accelerometer, gyroscope, game rotation vector, any other

struct Report {
  StreamCheck frames;
  StreamCheck imu[kImuStreams];
  StreamCheck bus;
  std::uint64_t frame_size_changes = 0;  // a frame whose size differs from the one before
  std::uint64_t imu_restarts = 0;
};

inline int imu_stream_index(std::uint8_t report_id) {
  switch (report_id) {
    case 0x01: return 0;
    case 0x02: return 1;
    case 0x08: return 2;
    default: return 3;
  }
}

class Core {
 public:
  void on_frame(const FrameIn& f) {
    if (r_.frames.count > 0 && (f.width != width_ || f.height != height_)) ++r_.frame_size_changes;
    width_ = f.width;
    height_ = f.height;
    r_.frames.note(f.t_ns);
  }

  void on_imu(const ImuIn& s) { r_.imu[imu_stream_index(s.report_id)].note(s.t_ns); }

  void on_imu_restart(const ImuRestartIn&) { ++r_.imu_restarts; }

  void on_bus(const BusIn& m) { r_.bus.note(m.t_ns); }

  const Report& report() const { return r_; }

 private:
  Report r_;
  int width_ = 0;
  int height_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_SLAM_LIB_HPP
