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

}  // namespace capture_stamps

#endif
