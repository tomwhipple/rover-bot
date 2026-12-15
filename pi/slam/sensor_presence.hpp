// pi/slam/sensor_presence.hpp: is a sensor THERE and WORKING, said once for the whole service (rover-bot#240, docs/2026-12-15-sensor-presence.md).
//
// The owner's rule (2026-12-15): a sensor is used by the mapper, and shown, only while it is there and working, and the mapper says so when it
// is not. "There" is not "the device node opened": it is "the device answered", i.e. a valid report arrived lately.
//
//   ImuPresence   written by whoever produces gyro reports (the IMU thread, or the twin's simulated gyro), read by the explore service. Lock free.
//   judge_gyro()  what a run does about the gyro, from the presence, the settings and whether the filter has ever had a gyro frame.
//   bounded_call  runs a call that may block in the kernel (an I2C transaction on a bus held low) on a helper thread, with a deadline.
//
// PLAIN LOGIC: no allocation in the verdict (it writes into a caller's buffer), no clock of its own (the caller's boot-clock time is passed in).
#ifndef ROVER_SLAM_SENSOR_PRESENCE_HPP
#define ROVER_SLAM_SENSOR_PRESENCE_HPP

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>

namespace rover {
namespace slam {

// The newest valid report of one sensor. note() is the producer's (one thread); the rest is any thread's.
class ImuPresence {
 public:
  void note(std::int64_t t_ns) {
    last_ns_.store(t_ns, std::memory_order_release);
    count_.fetch_add(1, std::memory_order_relaxed);
    seen_.store(true, std::memory_order_release);
  }
  // A report arrived within window_ns before now_ns (a report stamped after now_ns, by a clock race, counts as just now).
  bool fresh(std::int64_t now_ns, std::int64_t window_ns) const {
    if (!seen_.load(std::memory_order_acquire)) return false;
    return now_ns - last_ns_.load(std::memory_order_acquire) <= window_ns;
  }
  bool ever_seen() const { return seen_.load(std::memory_order_acquire); }  // in this service's lifetime
  std::int64_t last_ns() const { return last_ns_.load(std::memory_order_acquire); }
  std::uint64_t reports() const { return count_.load(std::memory_order_relaxed); }

 private:
  std::atomic<std::int64_t> last_ns_{0};
  std::atomic<std::uint64_t> count_{0};
  std::atomic<bool> seen_{false};
};

// What the settings say about the gyro: expected (an IMU is configured, or the twin supplies a gyro), whether a silent one refuses a run
// (slam_require_imu) and how lately a report must have come (slam_imu_window_ms).
struct GyroPolicy {
  bool expected = false;
  bool require = false;
  std::int64_t window_ns = 1500000000;
};

enum class GyroMode {
  kGyro,             // reports are arriving: the gyro's protections are on
  kNoGyroNotConfigured,  // no IMU is configured (--no-imu, slam_imu_*_us all 0): a declared no-gyro run
  kNoGyroSilent,     // an IMU is configured and has never answered in this service's lifetime: a declared no-gyro run (or a refusal)
  kGyroLost,         // an IMU that was seen in this service's lifetime is silent now: today's behaviour (hold the wheels, end after 9 s)
};

struct GyroVerdict {
  GyroMode mode = GyroMode::kGyro;
  bool refuse = false;  // slam_require_imu and the gyro is not answering
  bool no_gyro() const { return mode == GyroMode::kNoGyroNotConfigured || mode == GyroMode::kNoGyroSilent; }
};

// A null presence means nobody is judging (a harness without the IMU thread): the gyro is taken as on, and the explorer's own per-frame rules stand.
inline GyroVerdict judge_gyro(const GyroPolicy& p, const ImuPresence* presence, std::int64_t now_ns) {
  GyroVerdict v;
  if (presence == nullptr) return v;
  const bool seen = presence->ever_seen();
  const bool fresh = presence->fresh(now_ns, p.window_ns);
  if (fresh) {
    v.mode = GyroMode::kGyro;
    return v;
  }
  if (!p.expected) {
    v.mode = GyroMode::kNoGyroNotConfigured;
    return v;
  }
  v.mode = seen ? GyroMode::kGyroLost : GyroMode::kNoGyroSilent;
  v.refuse = p.require;
  return v;
}

// The words, for the start-up line, the recording's meta, the summary and MapStatus (reply_text, end_text): what is wrong, and what is off.
// `buf` gets at most cap-1 characters. The no-gyro table is the same in each (docs/2026-12-15-sensor-presence.md).
inline const char* gyro_protections_off() {
  return "off: gyro heading hold, gyro turn limit and gyro wait, tilt backstop, IMU rest witness (the camera's far-field turn and the wheels carry the heading)";
}

// `brief`: the form that fits MapStatus's 120-character texts (reply_text, end_text).
inline void gyro_words(const GyroVerdict& v, const GyroPolicy& p, std::int64_t seen_ago_ns, char* buf, std::size_t cap, bool brief = false) {
  const double window_s = static_cast<double>(p.window_ns) / 1e9;
  const char* off = brief ? "gyro hold, turn limit, tilt stop off" : gyro_protections_off();
  switch (v.mode) {
    case GyroMode::kGyro:
      std::snprintf(buf, cap, "gyro on");
      break;
    case GyroMode::kNoGyroNotConfigured:
      std::snprintf(buf, cap, "NO GYRO: no IMU configured; %s", off);
      break;
    case GyroMode::kNoGyroSilent:
      if (v.refuse) std::snprintf(buf, cap, "not started: IMU configured but silent for %.1f s (slam_require_imu = on)", window_s);
      else std::snprintf(buf, cap, "NO GYRO: imu absent: no report in %.1f s; %s", window_s, off);
      break;
    case GyroMode::kGyroLost:
      if (v.refuse) std::snprintf(buf, cap, "not started: IMU seen but silent for %.1f s (slam_require_imu = on)", window_s);
      else if (brief) std::snprintf(buf, cap, "gyro AWAY (last report %.1f s ago): wheels held, run ends after 9 s", static_cast<double>(seen_ago_ns) / 1e9);
      else std::snprintf(buf, cap, "gyro AWAY (last report %.1f s ago): the wheels are held until it is back, the run ends after 9 s without it", static_cast<double>(seen_ago_ns) / 1e9);
      break;
  }
}

// ---- a call that may never return ----
//
// An I2C transaction on a bus whose line is held low can block in the kernel, in a state a signal does not reach (rover-bot#240: minutes, and
// unkillable). So a call that touches such a bus runs on a helper thread and the caller waits for it with a deadline on the monotonic clock.
// On timeout the helper is DETACHED: it goes on, in the kernel, with nothing of the caller's to trip over, because everything it uses is held by
// the shared state it owns a reference to (the function and its result are in the State; the caller's stack is not touched after the timeout).
// What the function itself references (a bus object) must therefore outlive the process or be leaked by the caller on a timeout (see main.cpp).
//
// Returns true when the call finished in time (its result in *out), false when it did not (the helper is left behind).
template <class R>
class BoundedCall {
 public:
  template <class F>
  static bool run(F fn, std::int64_t deadline_ns, R* out) {
    auto st = std::make_shared<State>();
    std::thread t([st, fn]() mutable {
      R r = fn();
      std::lock_guard<std::mutex> lk(st->mu);
      st->result = std::move(r);
      st->done = true;
      st->cv.notify_all();
    });
    std::unique_lock<std::mutex> lk(st->mu);
    const bool ok = st->cv.wait_for(lk, std::chrono::nanoseconds(deadline_ns), [&] { return st->done; });  // (steady clock inside)
    if (ok) {
      *out = std::move(st->result);
      lk.unlock();
      t.join();
      return true;
    }
    lk.unlock();
    t.detach();
    return false;
  }

 private:
  struct State {
    std::mutex mu;
    std::condition_variable cv;
    bool done = false;
    R result{};
  };
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_SENSOR_PRESENCE_HPP
