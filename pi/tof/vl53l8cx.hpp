// pi/tof/vl53l8cx.hpp: a reader for the rover's VL53L8CX time-of-flight sensor (rover-bot#143), C++17.
// It drives ST's Ultra Lite Driver (pi/tof/vendor/, reviewed: ~/code/claude-runs/reviews/rover-bot-143-vl53l8cx-uld.review.md)
// through the platform layer in pi/tof/vl53l8cx_port.{hpp,cpp}, over a Transport (tof_transport.hpp:
// the kernel's i2c-dev, or the simulated sensor of pi/tof/sim_sensor.hpp in the tests), and hands out
// rover::slam::TofFrame (pi/slam/tof_frame.hpp). The same standing as the IMU's reader
// (pi/imu/bno08x.hpp): a step() that does one unit of work and says when to be called again, never
// sleeps or loops on the bus without a bound, counts everything that goes wrong, and starts the sensor
// over by itself when it stops answering.
//
// WHERE THE FACTS COME FROM. "[doc]" is ST's DS14161 (datasheet, rev 12), UM3109 (the driver's user
// manual, rev 7) or the driver's own source (pi/tof/vendor); "[sim]" is what the simulated sensor does,
// which is made from the driver's source and is NOT the sensor. Nothing here has run on a real sensor:
// the part was ordered on 2026-12-09. docs/2026-12-09-tof-pi-side.md lists what the bench has to decide.
//
// ONE ATTEMPT (begin_attempt): the device id is read (a wrong or missing one ends the attempt in a few
// milliseconds), vl53l8cx_init() reboots the sensor's MCU and uploads its 84 KB firmware [doc: UM3109 4.2]
// through the platform layer (the progress is reported while it goes, the attempt has a deadline), then
// the resolution, the ranging frequency, the ranging mode, the target order and the sharpener are set
// and ranging starts. The first bus error or the deadline ends the attempt; the driver returns at once
// (vl53l8cx_port.hpp), and the reader backs off 0.2 s doubling to 5 s and tries again. A restart
// does not stop the old ranging session first: init reboots the sensor's MCU.
//
// RUNNING. The INT pin is not wired (no free header pin: docs/2026-12-09-tof-pi-side.md), so the reader
// polls the 4-byte data-ready word. After a frame was found ready it does not poll until `early_fraction`
// of the frame period has passed, then every poll_ns: at 10 Hz about a dozen empty polls of 75 wire bits
// a frame, instead of the 40 that polling every 2 ms all the time costs. A ready frame is read in one driver call (452 bytes, cut into transactions by the platform
// layer), checked against the header/footer ids the driver compares [doc: source, vl53l8cx_get_ranging_data:
// a frame whose header id differs from its footer id is "corrupted"], and decoded.
//
// WHAT THE FRAME HOLDS. side x side zones, row-major, row 0 on top, column 0 on the left, as seen from
// BEHIND the sensor looking out. The sensor's zone ids run along a row of its detector, whose lens turns
// the picture upside down and left to right: zone 0 is the top RIGHT of the scene [doc: UM3109 2.2,
// DS14161 8.1.3]. So scene (row r, column c) is zone r*side + (side-1-c). [doc, not seen on a device:
// bench step 6 of the document checks it with a hand over one side.] Config::flip_rows/flip_cols undo
// it if the device disagrees. For 4x4 the frame uses the first 16 entries of each array.
//   range_mm  the zone's distance, 0 when the sensor sees no target there (target count 0);
//   sigma_mm  the sensor's estimate of that range's standard deviation, in mm;
//   status    the sensor's target status as it gives it (255 when no target is detected [doc: UM3109 5.5]);
//   valid     1 for status 5 and 9: "5 & 9 means ranging OK" [doc: the driver's header, vl53l8cx_api.h];
//             UM3109 5.5 rates 5 as 100 % valid and 6 and 9 as 50 %; status 6 ("wrap around not
//             performed, typically the first range") is not taken here.
//
// FRAMES LOST (frames_lost) are counted from the stream count in the frame's first byte, taken to go up by one a
// frame, 0..254 (count_modulus 255) [doc: the driver, "auto-incremented at each range"; it treats 255 as "no
// frame"]. THE REAL SENSOR DOES NOT COUNT SO [device]: clean runs gave 1919 for 302 frames at 5 Hz in 60 s
// (2026-12-14) and the same 1919 for 302 frames at 10 Hz in 30 s (2026-12-26), 120 in 8 s and 629 in 25 s at 5 Hz.
// 1919 real losses in those 30 s would be a sensor making 74 frames a second, over its 15; and no other place for the wrap
// gives all three (each wrap would add the same number, and 120 and 629 share no divisor but 1). So frames_lost is no
// loss on this sensor. What the count does instead is not known: count_steps_other and count_step[] record it.
// frames_missed is the loss by the clock: a time between two good frames of one and a half periods or more is one
// or more frames that did not come (or came late: it cannot tell).
#ifndef ROVER_TOF_VL53L8CX_HPP
#define ROVER_TOF_VL53L8CX_HPP

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "../slam/tof_frame.hpp"
#include "vl53l8cx_port.hpp"

namespace rover {
namespace tof {

using Frame = rover::slam::TofFrame;

// ST's target status codes the reader names [doc: UM3109 5.5].
constexpr std::uint8_t kStatusValid = 5;
constexpr std::uint8_t kStatusValidLargePulse = 9;
constexpr std::uint8_t kStatusNoTarget = 255;

struct Config {
  int side = 8;                      // 8 (8x8, up to 15 Hz) or 4 (4x4, up to 60 Hz) [doc: UM3109 4.4]
  int hz = 10;                       // ranging frequency, 1 to 15 (8x8) or 1 to 60 (4x4)
  bool continuous = true;            // continuous ranging (best range and ambient light immunity, about 215 mW
                                     // [doc: DS14161 7.4]) or autonomous (the VCSEL on for integration_ms)
  int integration_ms = 0;            // autonomous mode only, 2 to 1000; 0 leaves ST's default (5 ms)
  int sharpener_percent = -1;        // 0 to 99; -1 leaves ST's default (UM3109 4.8: 5 %)
  int target_order = 1;              // 1 closest first, 2 strongest first (ST's default). The closest is the
                                     // one a rover has to stop for.
  bool flip_rows = false;            // undo the documented orientation if the device shows another
  bool flip_cols = false;
  std::int64_t start_timeout_ns = 30000000000;   // a whole attempt, the firmware upload included
  std::int64_t call_timeout_ns = 2000000000;     // any one driver call while running
  std::int64_t poll_ns = 2000000;                // between polls of the data-ready word
  double early_fraction = 0.7;                   // after a frame, no poll until this part of the period
  std::int64_t stall_ns = 0;                     // no GOOD frame for this long (none at all, or only corrupted or refused ones): start
                                                 // over; 0: 5 periods, at least 1 s
  int max_poll_errors = 3;                       // failed driver calls in a row: start over
  int count_modulus = 255;                       // see FRAMES LOST above
  std::int64_t backoff_min_ns = 200000000;
  std::int64_t backoff_max_ns = 5000000000;
};

// A step of the stream count that was not +1: frame `frame` (1 the first read) had `to`, the one before it `from`.
struct CountStep {
  std::uint64_t frame = 0;
  std::uint8_t from = 0;
  std::uint8_t to = 0;
};
constexpr std::size_t kCountStepsKept = 24;

struct Stats {
  std::uint64_t attempts = 0;        // starts, the first included
  std::uint64_t restarts = 0;        // running sensors given up on (bus errors, silence, only bad frames)
  std::uint64_t bad_frame_restarts = 0;  // ... of them, because frames came but none was good (corrupted or refused) for stall_ns, or
                                         // max_poll_errors refused ones came in a row (rover-bot#240 gap 9)
  std::uint64_t failed_attempts = 0; // starts that did not reach ranging
  std::uint64_t frames = 0;          // delivered
  std::uint64_t frames_lost = 0;     // by the stream count, if it went up by one a frame: on the real sensor it does not (FRAMES LOST above)
  std::uint64_t frames_missed = 0;   // by the clock: whole periods without a good frame, restarts included
  std::uint64_t count_steps_one = 0;    // the stream count went up by one from one frame read to the next
  std::uint64_t count_steps_other = 0;  // ... or did anything else; the first kCountStepsKept of them:
  CountStep count_step[kCountStepsKept];
  std::uint64_t corrupted = 0;       // read whole, but the driver's header/footer check failed: dropped
  std::uint64_t rejected = 0;        // read whole, but its block headers were refused before the driver parsed them: dropped
  std::uint64_t bad_size = 0;        // starts that ended because the driver's frame size was not the expected one
  std::uint64_t polls = 0;
  std::uint64_t empty_polls = 0;     // polls that found no new frame
  std::uint64_t bus_errors = 0;      // transactions the bus refused or broke
  std::uint64_t timeouts = 0;        // attempts and calls that ran out of time, and frames that never came
  std::uint64_t driver_errors = 0;   // the driver said no with no bus error behind it (status in last_status)
  std::uint64_t wrong_device = 0;    // something answered at the address that is not a VL53L8CX
  std::uint8_t last_status = 0;      // the driver's last nonzero status
  int last_errno = 0;
  std::int64_t last_start_ns = 0;    // how long the last start took (to ranging), 0 until one succeeded
  std::uint64_t firmware_bytes = 0;  // sent in the last attempt
  std::int64_t first_frame_ns = 0;
  std::int64_t last_frame_ns = 0;
  std::int64_t max_frame_gap_ns = 0;
  std::int8_t silicon_temp_degc = 0;
};

enum class State : std::uint8_t { kStart, kRunning, kBackoff, kStopped };

inline const char* state_name(State s) {
  switch (s) {
    case State::kStart: return "start";
    case State::kRunning: return "running";
    case State::kBackoff: return "backoff";
    case State::kStopped: return "stopped";
  }
  return "?";
}

// ---------------------------------------------------------------------------------------------
// Decoding: the driver's results into the shared frame. Pure; no bus.

inline bool status_is_valid(std::uint8_t status) {
  return status == kStatusValid || status == kStatusValidLargePulse;
}

// What the driver reads per frame in this build (pi/tof/uld_config.h): the 24 bytes of header and footer,
// the start, metadata and common-data blocks (4 + 16 + 8) and four blocks of 4 header bytes and
// 1, 2, 2 and 1 bytes a zone.
inline std::uint32_t expected_frame_bytes(int side) { return 68u + 6u * static_cast<std::uint32_t>(side * side); }

inline void decode_results(const VL53L8CX_ResultsData& r, int side, bool flip_rows, bool flip_cols,
                           std::int64_t boot_ns, Frame* f) {
  const int n = side * side;
  *f = Frame{};
  f->boot_ns = static_cast<std::uint64_t>(boot_ns);
  f->side = static_cast<std::uint8_t>(side);
  for (int z = 0; z < n; ++z) {
    int row = z / side;
    int col = side - 1 - (z % side);
    if (flip_rows) row = side - 1 - row;
    if (flip_cols) col = side - 1 - col;
    const int i = row * side + col;
    const std::uint8_t targets = r.nb_target_detected[z];
    const std::uint8_t status = r.target_status[z];
    const int dist = r.distance_mm[z];
    f->status[static_cast<std::size_t>(i)] = status;
    if (targets == 0 || status == kStatusNoTarget || dist <= 0) continue;
    f->range_mm[static_cast<std::size_t>(i)] = static_cast<std::uint16_t>(std::min(dist, 65535));
    f->sigma_mm[static_cast<std::size_t>(i)] = r.range_sigma_mm[z];
    f->valid[static_cast<std::size_t>(i)] = status_is_valid(status) ? 1 : 0;
  }
}

// ---------------------------------------------------------------------------------------------
// The reader

class Vl53l8cx {
 public:
  // The progress of the firmware upload, while a start is under way: (bytes sent, total).
  using Progress = void (*)(void* ctx, std::size_t sent, std::size_t total);

  Vl53l8cx(Transport& tr, const Config& cfg) : tr_(tr), cfg_(cfg) {
    port_.tr = &tr;
    if (cfg_.stall_ns == 0) cfg_.stall_ns = std::max<std::int64_t>(1000000000, 5 * period_ns());
  }

  void set_progress(Progress fn, void* ctx) {
    port_.progress = fn;
    port_.progress_ctx = ctx;
  }

  State state() const { return state_; }
  const Stats& stats() const { return stats_; }
  const Config& config() const { return cfg_; }
  std::int64_t period_ns() const { return 1000000000 / std::max(1, cfg_.hz); }

  // One unit of work. on_frame(const Frame&) gets every frame. Returns the boot-clock time at which to
  // be called again. A start blocks for as long as it takes (seconds on the software bus: the firmware
  // is 84 KB); nothing else does.
  template <class F>
  std::int64_t step(F&& on_frame) {
    const std::int64_t now = tr_.now_ns();
    switch (state_) {
      case State::kStart:
        return begin_attempt(now);
      case State::kRunning:
        return run(now, on_frame);
      case State::kBackoff:
        if (now < backoff_until_) return backoff_until_;
        state_ = State::kStart;
        return now;
      case State::kStopped:
        break;
    }
    return now + 1000000000;
  }

  // Stops ranging (best effort, 2 s at most) and the reader. True if the sensor accepted it.
  bool shutdown() {
    bool ok = true;
    if (state_ == State::kRunning) {
      port_.rearm(tr_.now_ns() + cfg_.call_timeout_ns);
      ok = vl53l8cx_stop_ranging(&port_.dev) == 0;
      port_.end();
      sync_port_counts();
    }
    state_ = State::kStopped;
    return ok;
  }

  const PortCounters& port_counters() const { return port_.counters; }

 private:
  void sync_port_counts() {
    stats_.bus_errors = port_.counters.bus_errors;
    stats_.timeouts = port_.counters.timeouts + stall_timeouts_;
    stats_.firmware_bytes = port_.counters.firmware_bytes;
    if (port_.counters.last_errno != 0) stats_.last_errno = port_.counters.last_errno;
  }

  void fail_attempt(std::int64_t now, bool was_running) {
    sync_port_counts();
    if (was_running) {
      ++stats_.restarts;
    } else {
      ++stats_.failed_attempts;
    }
    if (backoff_ns_ == 0) {
      backoff_ns_ = cfg_.backoff_min_ns;
    } else {
      backoff_ns_ = std::min(backoff_ns_ * 2, cfg_.backoff_max_ns);
    }
    if (was_running) backoff_ns_ = cfg_.backoff_min_ns;   // a sensor that ran gets the quick retry
    backoff_until_ = now + backoff_ns_;
    state_ = State::kBackoff;
    poll_errors_ = 0;
    rejected_run_ = 0;
    bad_since_good_ = 0;
  }

  // Records a driver status that is not OK: a bus error or a timeout is in the port's counters already.
  std::uint64_t io_errors() const { return port_.counters.bus_errors + port_.counters.timeouts; }

  // io_before: io_errors() when the calls began. A status with no bus error or timeout since is the
  // driver's own (a setting it refused, a checksum, a laser safety fault).
  void note_status(std::uint8_t status, std::uint64_t io_before) {
    if (status == 0) return;
    stats_.last_status = status;
    if (io_errors() == io_before) ++stats_.driver_errors;
  }

  std::int64_t begin_attempt(std::int64_t now) {
    ++stats_.attempts;
    port_.begin(now + cfg_.start_timeout_ns);
    const std::uint64_t io0 = io_errors();
    std::uint8_t st = 0;
    std::uint8_t is_alive = 0;
    st = vl53l8cx_is_alive(&port_.dev, &is_alive);
    if (st == 0 && is_alive == 0) {
      ++stats_.wrong_device;
      st = VL53L8CX_STATUS_ERROR;
    }
    if (st == 0) st = vl53l8cx_init(&port_.dev);
    if (st == 0) st = vl53l8cx_set_resolution(&port_.dev, cfg_.side == 4 ? VL53L8CX_RESOLUTION_4X4 : VL53L8CX_RESOLUTION_8X8);
    if (st == 0) st = vl53l8cx_set_ranging_frequency_hz(&port_.dev, static_cast<std::uint8_t>(cfg_.hz));
    if (st == 0) {
      st = vl53l8cx_set_ranging_mode(&port_.dev, cfg_.continuous ? VL53L8CX_RANGING_MODE_CONTINUOUS : VL53L8CX_RANGING_MODE_AUTONOMOUS);
    }
    if (st == 0 && !cfg_.continuous && cfg_.integration_ms > 0) {
      st = vl53l8cx_set_integration_time_ms(&port_.dev, static_cast<std::uint32_t>(cfg_.integration_ms));
    }
    if (st == 0) st = vl53l8cx_set_target_order(&port_.dev, static_cast<std::uint8_t>(cfg_.target_order));
    if (st == 0 && cfg_.sharpener_percent >= 0) {
      st = vl53l8cx_set_sharpener_percent(&port_.dev, static_cast<std::uint8_t>(cfg_.sharpener_percent));
    }
    if (st == 0) st = vl53l8cx_start_ranging(&port_.dev);
    // The review's condition 4: no frame is read unless the size the driver will read is the one this
    // build and resolution make (68 + 6 bytes a zone: 452 at 8x8, 164 at 4x4) and fits its buffer.
    if (st == 0 && (port_.dev.data_read_size != expected_frame_bytes(cfg_.side) ||
                    port_.dev.data_read_size > sizeof port_.dev.temp_buffer)) {
      ++stats_.bad_size;
      st = VL53L8CX_STATUS_ERROR;
    }
    const std::int64_t done = tr_.now_ns();
    port_.end();
    sync_port_counts();
    if (st != 0) {
      note_status(st, io0);
      fail_attempt(done, false);
      return backoff_until_;
    }
    stats_.last_start_ns = done - now;
    backoff_ns_ = 0;
    state_ = State::kRunning;
    last_frame_seen_ns_ = done;   // the stall clock starts when ranging does
    have_count_ = false;
    next_poll_ = done + cfg_.poll_ns;
    poll_errors_ = 0;
    return next_poll_;
  }

  template <class F>
  std::int64_t run(std::int64_t now, F&& on_frame) {
    if (now < next_poll_) return next_poll_;
    // The stall clock runs from the last GOOD frame (or the start): a sensor that sends only corrupted or refused frames is as useless as a
    // silent one, and is started over the same way (rover-bot#240 gap 9); which of the two it was is counted apart.
    if (now - last_frame_seen_ns_ > cfg_.stall_ns) {
      if (bad_since_good_ > 0 && now - last_bad_ns_ <= 2 * period_ns()) {  // bad frames were still coming: not a silence
        ++stats_.bad_frame_restarts;
      } else {
        ++stall_timeouts_;
      }
      sync_port_counts();
      fail_attempt(now, true);
      return backoff_until_;
    }
    ++stats_.polls;
    port_.rearm(now + cfg_.call_timeout_ns);
    const std::uint64_t io0 = io_errors();
    const std::uint64_t bad0 = port_.counters.bad_frames;
    std::uint8_t ready = 0;
    std::uint8_t st = vl53l8cx_check_data_ready(&port_.dev, &ready);
    const std::uint8_t ready_count = port_.dev.streamcount;   // the driver has taken the frame's count as seen
    if (st == 0 && ready != 0) {
      results_ = VL53L8CX_ResultsData{};
      st = vl53l8cx_get_ranging_data(&port_.dev, &results_);
    } else if (st == 0) {
      ++stats_.empty_polls;
    }
    const std::int64_t after = tr_.now_ns();
    port_.end();
    sync_port_counts();
    const bool refused = port_.counters.bad_frames != bad0;   // the platform layer zeroed a frame it would not pass on
    if (refused) {
      // Not a bus fault: the frame came whole but its headers were not ones the driver may parse. Dropped,
      // and not read again (the driver's stream count was zeroed with the buffer: it is set to the frame's
      // own, so the sensor's next frame is the next one found ready); it shows as a gap in the counts, a
      // lost frame. A sensor that gives nothing else is started over. (It does not hold off the stall clock: a good frame does.)
      ++stats_.rejected;
      stats_.last_status = st;
      port_.dev.streamcount = ready_count;
      ++bad_since_good_;
      last_bad_ns_ = after;
      if (++rejected_run_ >= cfg_.max_poll_errors) {
        ++stats_.bad_frame_restarts;
        fail_attempt(after, true);
        return backoff_until_;
      }
      next_poll_ = now + static_cast<std::int64_t>(cfg_.early_fraction * static_cast<double>(period_ns()));
      return next_poll_;
    }
    if (st != 0 && st != VL53L8CX_STATUS_CORRUPTED_FRAME) {
      note_status(st, io0);
      if (++poll_errors_ >= cfg_.max_poll_errors) {
        fail_attempt(after, true);
        return backoff_until_;
      }
      next_poll_ = after + cfg_.poll_ns;
      return next_poll_;
    }
    poll_errors_ = 0;
    if (ready == 0) {
      next_poll_ = after + cfg_.poll_ns;
      return next_poll_;
    }
    // A frame was read (whole): the stream count says whether the one before it was missed.
    note_count(port_.dev.streamcount);
    // The next poll counts from when this frame was found ready (not from the end of its read, which on
    // the software bus takes a third of the period): the next frame is found within a poll of being made.
    next_poll_ = now + static_cast<std::int64_t>(cfg_.early_fraction * static_cast<double>(period_ns()));
    if (st == VL53L8CX_STATUS_CORRUPTED_FRAME) {  // dropped; it does not hold off the stall clock (above)
      ++stats_.corrupted;
      stats_.last_status = st;
      ++bad_since_good_;
      last_bad_ns_ = after;
      return next_poll_;
    }
    last_frame_seen_ns_ = after;
    bad_since_good_ = 0;
    rejected_run_ = 0;
    decode_results(results_, cfg_.side, cfg_.flip_rows, cfg_.flip_cols, after, &frame_);
    stats_.silicon_temp_degc = results_.silicon_temp_degc;
    ++stats_.frames;
    if (stats_.first_frame_ns == 0) stats_.first_frame_ns = after;
    if (stats_.last_frame_ns != 0) {
      const std::int64_t gap = after - stats_.last_frame_ns;
      stats_.max_frame_gap_ns = std::max(stats_.max_frame_gap_ns, gap);
      stats_.frames_missed += static_cast<std::uint64_t>(std::max<std::int64_t>(0, (gap + period_ns() / 2) / period_ns() - 1));
    }
    stats_.last_frame_ns = after;
    on_frame(static_cast<const Frame&>(frame_));
    return next_poll_;
  }

  void note_count(std::uint8_t count) {
    const int m = cfg_.count_modulus;
    ++counted_;
    if (have_count_) {
      if (count == last_count_ + 1 || (m > 1 && count == (last_count_ + 1) % m)) {
        ++stats_.count_steps_one;
      } else {
        if (stats_.count_steps_other < kCountStepsKept) {
          stats_.count_step[stats_.count_steps_other] = CountStep{counted_, static_cast<std::uint8_t>(last_count_), count};
        }
        ++stats_.count_steps_other;
      }
    }
    if (have_count_ && m > 1) {
      const int expected = (last_count_ + 1) % m;
      const int got = count % m;
      stats_.frames_lost += static_cast<std::uint64_t>(((got - expected) % m + m) % m);
    }
    last_count_ = count;
    have_count_ = true;
  }

  Transport& tr_;
  Config cfg_;
  Port port_;
  State state_ = State::kStart;
  Stats stats_;
  VL53L8CX_ResultsData results_{};
  Frame frame_;
  std::int64_t backoff_until_ = 0;
  std::int64_t backoff_ns_ = 0;
  std::int64_t next_poll_ = 0;
  std::int64_t last_frame_seen_ns_ = 0;
  std::uint64_t stall_timeouts_ = 0;
  int poll_errors_ = 0;
  int rejected_run_ = 0;
  std::uint64_t bad_since_good_ = 0;   // corrupted and refused frames since the last good one (or the start)
  std::int64_t last_bad_ns_ = 0;       // when the last of them was read
  int last_count_ = 0;
  std::uint64_t counted_ = 0;          // frames whose stream count was read
  bool have_count_ = false;
};

}  // namespace tof
}  // namespace rover

#endif  // ROVER_TOF_VL53L8CX_HPP
