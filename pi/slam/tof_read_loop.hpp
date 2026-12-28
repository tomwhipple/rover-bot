// pi/slam/tof_read_loop.hpp: roverslam's producer of time-of-flight frames from the real sensor (rover-bot#228,
// docs/2026-12-15-tof-in-roverslam.md). A thread of its own (rs-tofrd, slam_app.hpp set_tof_reader) steps the sensor's reader and
// hands every frame to SlamApp::push_tof, which records it (the console reads it from the record on the bus) and gives it to the map
// when the map has a time-of-flight layer. Switched by slam_tof_read (default off).
//
// The reader itself is pi/tof/vl53l8cx.hpp, as tof_dump uses it; pi/tof/tof_source.hpp puts it behind TofSource below, over the
// bus the IMU shares (bus 3). This file has no driver and no bus in it, so the loop is tested on the host with any source.
//
// What the loop promises roverslam:
//   * it never blocks anything but its own thread, and it never ends roverslam: a missing sensor, a bus error, a sensor that stops
//     answering are the reader's to recover from (it starts the sensor over, backing off 0.2 s doubling to 5 s), and the loop's to log;
//   * it ends within one bus transaction of the stop flag (the source's bus refuses every call once the flag is set: TofSource::set_cancel),
//     and then stops the sensor's ranging, best effort, if it was ranging;
//   * the first start waits start_delay_ns, so that the IMU's own start (its reset and the report set-up) is done before the 84 KB of the
//     sensor's firmware go over the bus they share (the bench of 2026-12-14, #143: the one run where the IMU lost packets was the one
//     where the two readers started within the same second);
//   * it logs what changes, not every failure: ranging (again), a restart (and whether for silence or bus errors, or for frames that came
//     but were all bad), a start that failed at the 1st, 2nd, 4th, 8th... time, and a bad frame (corrupted or refused) at the 1st, 2nd, 4th...
#ifndef ROVER_SLAM_TOF_READ_LOOP_HPP
#define ROVER_SLAM_TOF_READ_LOOP_HPP

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <utility>

#include "sensor_presence.hpp"
#include "tof_frame.hpp"

namespace rover {
namespace slam {

// The reader's counts, as the loop reports them (pi/tof/vl53l8cx.hpp Stats says what each is).
struct TofReaderCounts {
  bool running = false;              // the sensor is ranging now
  std::uint64_t attempts = 0;        // starts, the first included
  std::uint64_t failed_attempts = 0; // starts that did not reach ranging
  std::uint64_t restarts = 0;        // a ranging sensor given up on and started over
  std::uint64_t bad_frame_restarts = 0;  // ... of them, for sending only corrupted or refused frames (rover-bot#240 gap 9)
  std::uint64_t frames = 0;
  std::uint64_t frames_lost = 0;
  std::uint64_t corrupted = 0;
  std::uint64_t rejected = 0;
  std::uint64_t bus_errors = 0;
  std::uint64_t timeouts = 0;
  std::uint64_t wrong_device = 0;
  int last_errno = 0;
  std::int64_t last_start_ns = 0;    // how long the last successful start took
  std::int64_t max_frame_gap_ns = 0;
};

// One sensor reader, on one bus. Every call but set_cancel is from the loop's thread.
class TofSource {
 public:
  TofSource() = default;
  TofSource(const TofSource&) = delete;
  TofSource& operator=(const TofSource&) = delete;
  virtual ~TofSource() = default;

  virtual std::int64_t now_ns() = 0;                 // the boot clock (the frames' clock)
  virtual void sleep_until(std::int64_t t_ns) = 0;   // on the boot clock
  // One unit of the reader's work; every frame to on_frame. Returns when to be called again. A start blocks for seconds (the
  // firmware upload) unless the cancel flag is set, which ends it within one transaction.
  virtual std::int64_t step(const std::function<void(const TofFrame&)>& on_frame) = 0;
  virtual TofReaderCounts counts() const = 0;
  // Once *flag is true no call reaches the bus and no wait of the driver's sleeps (null: none). Set from the loop's thread before
  // it runs and read by the bus calls on the same thread; the flag itself is set by another (SlamApp::stop).
  virtual void set_cancel(const std::atomic<bool>* flag) = 0;
  virtual bool shutdown() = 0;                       // stops the sensor's ranging (bounded: a call timeout); true if it accepted
  virtual std::string describe() const = 0;          // "VL53L8CX 8x8 at 5 Hz on /dev/i2c-3 at 0x29", for the log
};

struct TofLoopConfig {
  std::int64_t start_delay_ns = 2000000000;  // before the first start (the IMU's start first, above)
  std::int64_t max_sleep_ns = 50000000;      // the stop flag is looked at least this often while the loop waits
};

class TofReadLoop {
 public:
  using Log = std::function<void(const std::string&)>;

  TofReadLoop(TofSource* src, const TofLoopConfig& cfg, Log log) : src_(src), cfg_(cfg), log_(std::move(log)) {}

  // The reader's counts are published here after each step (not owned; before run()).
  void set_presence(TofPresence* p) { presence_ = p; }

  // What must hold before the sensor is touched: its device lock (single_owner.hpp), which another program (a tof_dump on the bench) may hold when
  // roverslam starts. gate(&why) true: go on; false: the sensor is not touched, the presence says "in use by another program", the loop logs it at
  // the 1st, 2nd, 4th... try and asks again every retry_ns until it is free or the loop is stopped (rover-bot#240, the review of PR #263). Before run().
  using Gate = std::function<bool(std::string* why)>;
  // `absent`, asked after a refusal: true when there is no such device node (an unplugged USB adapter, rover-bot#143), so that the presence
  // says that and not "in use by another program".
  void set_gate(Gate g, std::int64_t retry_ns = 5000000000, std::function<bool()> absent = {}) {
    gate_ = std::move(g);
    gate_retry_ns_ = retry_ns;
    gate_absent_ = std::move(absent);
  }

  // Runs until `stop` is set: every frame to sink(const TofFrame&). On the loop's own thread.
  template <class Sink>
  void run(const std::atomic<bool>& stop, Sink&& sink) {
    src_->set_cancel(&stop);
    if (gate_ && !wait_for_gate(stop)) {
      src_->set_cancel(nullptr);
      say("stopped before the sensor's device was free: it was not read");
      return;
    }
    say("reading " + src_->describe() + (cfg_.start_delay_ns > 0 ? ", first start in " + secs(cfg_.start_delay_ns) + " s" : std::string()));
    wait_until(stop, src_->now_ns() + cfg_.start_delay_ns);
    while (!stop.load(std::memory_order_acquire)) {
      const std::int64_t next = tick(sink);
      wait_until(stop, next);
    }
    src_->set_cancel(nullptr);  // (the stop command must reach the bus)
    last_ = src_->counts();
    if (last_.running) {
      const bool ok = src_->shutdown();
      say(ok ? "stopped the sensor's ranging" : "the sensor did not accept the stop command (it ranges until its power goes)");
    }
    last_ = src_->counts();
    say(summary());
  }

  // One step of the reader and what it changed, logged. Returns when to be called again. (run's body; the tests call it directly.)
  template <class Sink>
  std::int64_t tick(Sink&& sink) {
    const std::int64_t next = src_->step([&](const TofFrame& f) {
      ++delivered_;
      sink(f);
    });
    note(src_->counts());
    return next;
  }

  std::uint64_t delivered() const { return delivered_; }   // frames handed to the sink
  const TofReaderCounts& counts() const { return last_; }  // as of the last step (final once run has returned)
  std::uint64_t lines() const { return lines_; }            // log lines written

  std::string summary() const {
    char b[400];
    std::snprintf(b, sizeof b,
                  "frames %llu (lost by the sensor's count %llu, corrupted %llu, refused %llu, longest gap %.0f ms); starts %llu (failed %llu), "
                  "restarts %llu (for bad frames %llu); bus errors %llu, timeouts %llu, wrong device %llu",
                  static_cast<unsigned long long>(last_.frames), static_cast<unsigned long long>(last_.frames_lost),
                  static_cast<unsigned long long>(last_.corrupted), static_cast<unsigned long long>(last_.rejected),
                  static_cast<double>(last_.max_frame_gap_ns) / 1e6, static_cast<unsigned long long>(last_.attempts),
                  static_cast<unsigned long long>(last_.failed_attempts), static_cast<unsigned long long>(last_.restarts),
                  static_cast<unsigned long long>(last_.bad_frame_restarts),
                  static_cast<unsigned long long>(last_.bus_errors), static_cast<unsigned long long>(last_.timeouts),
                  static_cast<unsigned long long>(last_.wrong_device));
    return b;
  }

 private:
  static std::string secs(std::int64_t ns) {
    char b[32];
    std::snprintf(b, sizeof b, "%.1f", static_cast<double>(ns) / 1e9);
    return b;
  }
  static std::string errno_text(int e) {
    if (e == 0) return "none";
    return std::to_string(e) + " " + std::strerror(e) + (e == ENODEV ? " (its bus is gone: a USB adapter unplugged?)" : "");
  }
  static bool power_of_two(std::uint64_t n) { return n != 0 && (n & (n - 1)) == 0; }

  void say(const std::string& line) {
    ++lines_;
    if (log_) log_("time-of-flight: " + line);
  }

  // True once the gate lets the loop go on; false when stopped first.
  bool wait_for_gate(const std::atomic<bool>& stop) {
    std::uint64_t tries = 0;
    std::string why;
    while (!stop.load(std::memory_order_acquire)) {
      if (gate_(&why)) {
        if (presence_ != nullptr) {
          presence_->set_held_elsewhere(false);
          presence_->set_no_device(false);
        }
        if (tries > 0) say("the sensor's device is free now (after " + std::to_string(tries) + " tries): reading it");
        return true;
      }
      ++tries;
      if (presence_ != nullptr) {
        const bool absent = gate_absent_ && gate_absent_();
        presence_->set_held_elsewhere(!absent);
        presence_->set_no_device(absent);
      }
      if (power_of_two(tries)) {
        say("not read: " + why + " (try " + std::to_string(tries) + "; trying again every " + secs(gate_retry_ns_) + " s, the next line at try " +
            std::to_string(2 * tries) + ")");
      }
      wait_until(stop, src_->now_ns() + gate_retry_ns_);
    }
    return false;
  }

  void wait_until(const std::atomic<bool>& stop, std::int64_t until) {
    for (;;) {
      if (stop.load(std::memory_order_acquire)) return;
      const std::int64_t now = src_->now_ns();
      if (now >= until) return;
      src_->sleep_until(std::min(until, now + cfg_.max_sleep_ns));
    }
  }

  void note(const TofReaderCounts& c) {
    // Frames that came but could not be used (the driver's header/footer check, or headers the platform layer refused): dropped by the reader,
    // and said here at the 1st, 2nd, 4th... (rover-bot#240 gap 9: before, a stream of nothing else was neither logged nor started over).
    const std::uint64_t bad = c.corrupted + c.rejected, bad_before = last_.corrupted + last_.rejected;
    if (bad > bad_before) {
      for (std::uint64_t n = bad_before + 1; n <= bad; ++n) {
        if (!power_of_two(n)) continue;
        say("dropped a bad frame (corrupted " + std::to_string(c.corrupted) + ", refused " + std::to_string(c.rejected) + " so far, of " +
            std::to_string(c.frames + bad) + " read); the next line at bad frame " + std::to_string(2 * n));
        break;
      }
    }
    if (c.restarts > last_.restarts) {
      if (c.bad_frame_restarts > last_.bad_frame_restarts) {
        say("the sensor sent only bad frames while ranging (restart " + std::to_string(c.restarts) + "; corrupted " + std::to_string(c.corrupted) +
            ", refused " + std::to_string(c.rejected) + " so far): starting it over");
      } else {
        say("the sensor stopped answering while ranging (restart " + std::to_string(c.restarts) + "; bus errors " + std::to_string(c.bus_errors) +
            ", timeouts " + std::to_string(c.timeouts) + ", last errno " + errno_text(c.last_errno) + "): starting it over");
      }
    }
    if (c.failed_attempts > last_.failed_attempts && power_of_two(c.failed_attempts)) {
      std::string why = "last errno " + errno_text(c.last_errno);
      if (c.wrong_device > last_.wrong_device) why += ", something else answers at the address";
      say("the sensor did not start (failed starts " + std::to_string(c.failed_attempts) + " of " + std::to_string(c.attempts) + "; " + why +
          "); trying again, waiting up to 5 s between tries; the next line at failed start " + std::to_string(2 * c.failed_attempts));
    }
    if (c.running && !last_.running) {
      say("ranging (start " + std::to_string(c.attempts) + " took " + secs(c.last_start_ns) + " s; " + std::to_string(c.frames) +
          " frames before it)");
    }
    last_ = c;
    // The reader's counts, for whoever says whether the sensor is there (sensor_presence.hpp TofPresence, rover-bot#240 gap 4): after every step.
    if (presence_ != nullptr) presence_->set_reader(c.running, c.attempts, c.failed_attempts, c.restarts, c.last_errno);
  }

  TofSource* src_;
  TofPresence* presence_ = nullptr;
  Gate gate_;
  std::function<bool()> gate_absent_;
  std::int64_t gate_retry_ns_ = 5000000000;
  TofLoopConfig cfg_;
  Log log_;
  TofReaderCounts last_;
  std::uint64_t delivered_ = 0;
  std::uint64_t lines_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_TOF_READ_LOOP_HPP
