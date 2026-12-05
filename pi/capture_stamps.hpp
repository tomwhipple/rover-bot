// Capture times for rovercam's frames: rpicam-vid's per-frame metadata, paired with the frames and mapped
// onto the wall clock (the clock roverd stamps telemetry with).
//
// rpicam-vid --metadata FILE --metadata-format txt writes one record per encoded frame, in the order the
// frames leave on its video output: "Name=value" lines, then a blank line. Its SensorTimestamp is the
// start of the frame's exposure in ns on CLOCK_BOOTTIME (libcamera's definition; the kernel's buffer
// time, on the Pi the same as CLOCK_MONOTONIC, since a Pi does not suspend). Frame k of the video gets
// record k: they are paired by count, never by time.
#ifndef CAPTURE_STAMPS_HPP
#define CAPTURE_STAMPS_HPP

#include <cstdint>
#include <cstdlib>
#include <deque>
#include <string>

namespace capture_stamps {

// Stamps older than this at the frame's arrival, or later than its arrival, are not believed: the
// clocks or the pairing are wrong, and no capture time is better than a wrong one.
constexpr int64_t kMaxAgeNs = 2'000'000'000;

// The txt metadata stream, fed in whatever pieces it arrives in.
class MetadataParser {
 public:
  // Appends each record completed by these bytes to `out`: its SensorTimestamp, or -1 if it had none.
  void feed(const char* data, size_t n, std::deque<int64_t>& out) {
    for (size_t i = 0; i < n; i++) {
      const char c = data[i];
      if (c != '\n') {
        if (line_.size() < kMaxLine) line_.push_back(c);
        continue;
      }
      if (!line_.empty() && line_.back() == '\r') line_.pop_back();
      if (line_.empty()) {
        if (in_record_) out.push_back(ts_);
        in_record_ = false;
        ts_ = -1;
      } else {
        in_record_ = true;
        static const std::string key = "SensorTimestamp=";
        if (line_.compare(0, key.size(), key) == 0) ts_ = parse_ns(line_.substr(key.size()));
      }
      line_.clear();
    }
  }

 private:
  static constexpr size_t kMaxLine = 4096;

  static int64_t parse_ns(const std::string& s) {
    if (s.empty() || s.size() > 19 || s.find_first_not_of("0123456789") != std::string::npos) return -1;
    return static_cast<int64_t>(std::strtoll(s.c_str(), nullptr, 10));
  }

  std::string line_;
  bool in_record_ = false;
  int64_t ts_ = -1;
};

// Pairs frames with metadata records by count: the n-th frame taken gets the n-th record fed.
class Pairer {
 public:
  void feed(const char* data, size_t n) { parser_.feed(data, n, records_); }

  // True when the next frame's record has arrived.
  bool ready() const { return records_.size() > skip_; }

  // The next frame's SensorTimestamp (-1 if its record has not arrived or had none). A record that
  // arrives after its frame was taken is skipped when it comes.
  int64_t take() {
    int64_t ts = -1;
    if (ready()) {
      records_.erase(records_.begin(), records_.begin() + static_cast<std::ptrdiff_t>(skip_));
      skip_ = 0;
      ts = records_.front();
      records_.pop_front();
    } else {
      skip_ -= records_.size();
      records_.clear();
      skip_++;
    }
    return ts;
  }

 private:
  MetadataParser parser_;
  std::deque<int64_t> records_;
  size_t skip_ = 0;  // records still to come for frames already taken without one
};

// The two clocks read together: CLOCK_BOOTTIME and CLOCK_REALTIME (the wall clock), in ns.
struct ClockPair {
  int64_t boot_ns;
  int64_t wall_ns;
};

// The clocks rovercam reads and the wall clock's state, injectable so the host test can drive them:
// it must not depend on the machine's clocks, or on whether its clock happens to be synchronised.
class Clock {
 public:
  virtual ~Clock() = default;

  // The sensor's clock (CLOCK_BOOTTIME) and the wall clock (CLOCK_REALTIME) at one instant, in ns.
  virtual ClockPair read_pair() const = 0;

  // adjtimex() with no modes: false when it fails, or the status has STA_UNSYNC.
  virtual bool synchronised() const = 0;
};

// How far apart the clocks are re-read and the wall clock is re-asked about: at most once a second,
// never per frame, and never less often than that while frames keep coming.
constexpr int64_t kRecheckIntervalNs = 1'000'000'000;

// A frame's capture time on the wall clock, from its sensor time and the clocks read when the frame
// arrived; -1 when there is none to believe: no sensor time, a time after the arrival or over
// kMaxAgeNs before it, or not after the previous frame's (`prev_wall_ns`, -1 for none).
inline int64_t capture_wall_ns(int64_t sensor_ns, const ClockPair& arrived, int64_t prev_wall_ns) {
  if (sensor_ns < 0) return -1;
  const int64_t age = arrived.boot_ns - sensor_ns;
  if (age < 0 || age > kMaxAgeNs) return -1;
  const int64_t wall = arrived.wall_ns - age;
  if (prev_wall_ns >= 0 && wall <= prev_wall_ns) return -1;
  return wall;
}

// A frame's sensor time believed on the boot clock alone: the same arrival and age rules as
// capture_wall_ns, plus that it must be later than the previous frame's. No wall clock is involved,
// so it does not care whether the wall clock is synchronised or has stepped.
class SensorTime {
 public:
  // The frame's sensor time, or -1 when there is none to believe: no sensor time, a time after the
  // arrival or over kMaxAgeNs before it, or not after the previous frame's (`prev_ns_`, -1 for none).
  int64_t believable(int64_t sensor_ns, int64_t arrived_boot_ns) {
    if (sensor_ns < 0) return -1;
    const int64_t age = arrived_boot_ns - sensor_ns;
    if (age < 0 || age > kMaxAgeNs) return -1;
    if (prev_ns_ >= 0 && sensor_ns <= prev_ns_) return -1;
    prev_ns_ = sensor_ns;
    return sensor_ns;
  }

 private:
  int64_t prev_ns_ = -1;  // the previous frame's sensor time (-1 for none)
};

// Maps a stream of frames' sensor times onto the wall clock, keeping the state between them: whether
// the wall clock is synchronised, and the offset between the two clocks, re-measured on every
// re-check so a step of the wall clock is followed within a second instead of being measured once
// and kept.
class Mapper {
 public:
  explicit Mapper(const Clock& clock) : clock_(clock) {}

  // The frame's capture time on the wall clock, or -1 when there is none to believe: the wall clock
  // is not synchronised, no sensor time, a time after the arrival or over kMaxAgeNs before it, or not
  // after the previous frame's.
  int64_t capture_wall_ns(int64_t sensor_ns, const ClockPair& arrived) {
    if (last_check_boot_ns_ < 0 || arrived.boot_ns - last_check_boot_ns_ >= kRecheckIntervalNs) {
      recheck(arrived.boot_ns);
    }
    if (!synced_) return -1;
    // The arrival re-based on the offset measured at the re-check: the arrival's own wall clock may be
    // on the far side of a step that has happened since.
    const ClockPair rebased{arrived.boot_ns, arrived.boot_ns + offset_ns_};
    const int64_t wall = capture_stamps::capture_wall_ns(sensor_ns, rebased, prev_wall_ns_);
    if (wall >= 0) prev_wall_ns_ = wall;
    return wall;
  }

 private:
  void recheck(int64_t boot_ns) {
    const ClockPair p = clock_.read_pair();
    const int64_t offset = p.wall_ns - p.boot_ns;
    // A step of the wall clock: the offset moved more than the wall clock could have drifted since the
    // last re-check (it may slew, but only within the time that passed). The previous frame's capture
    // time is on the other side of the step, so the next frame starts a new run.
    if (last_check_boot_ns_ >= 0 &&
        std::llabs(offset - offset_ns_) > boot_ns - last_check_boot_ns_ + kMaxAgeNs) {
      prev_wall_ns_ = -1;
    }
    offset_ns_ = offset;
    synced_ = clock_.synchronised();
    last_check_boot_ns_ = boot_ns;
  }

  const Clock& clock_;
  int64_t offset_ns_ = 0;        // the wall clock minus the sensor's clock, from the last re-check
  bool synced_ = false;          // the wall clock's state from the last re-check
  int64_t last_check_boot_ns_ = -1;
  int64_t prev_wall_ns_ = -1;    // the previous frame's capture time (-1 for none)
};

}  // namespace capture_stamps

#endif
