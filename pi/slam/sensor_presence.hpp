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

// The time-of-flight sensor: expected (a reader is on, or the twin sends frames), and what its reader and its frames say. "On" only after the first ranging
// frame arrived (a device node that opened, a start that is still under way, a sensor that never starts: none of those is "on"), and not any more once no frame
// has come for a window. Written by the reader's thread (set_reader) and the frame sink (note_frame), read by anyone. Lock free.
class TofPresence {
 public:
  enum class State { kOff, kAbsent, kOn, kLost };

  void set_expected(bool e) { expected_.store(e, std::memory_order_release); }
  // Every ranging frame that enters: `now_ns` its arrival, `frame_ns` the frame's own time where it has one (TofFrame::boot_ns: the end of
  // its read on the rover, the twin's sensor time in the twin; 0 = none), both on the boot clock. Freshness is measured from the frame's own
  // time (rover-bot#240 gap 10: a frame that waited in a queue is as old as it is, not as old as its arrival); a frame with none, or one stamped
  // after its arrival (a clock that disagrees), counts from its arrival. Never earlier than a frame before it (one producer: the reader).
  void note_frame(std::int64_t now_ns, std::int64_t frame_ns = 0) {
    const std::int64_t t = frame_ns > 0 && frame_ns <= now_ns ? frame_ns : now_ns;
    if (frames_.fetch_add(1, std::memory_order_relaxed) == 0) first_ns_.store(t, std::memory_order_release);
    if (t > last_ns_.load(std::memory_order_relaxed)) last_ns_.store(t, std::memory_order_release);
  }
  // The reader's own counts, after each of its steps (tof_read_loop.hpp).
  void set_reader(bool running, std::uint64_t attempts, std::uint64_t failed, std::uint64_t restarts, int last_errno) {
    running_.store(running, std::memory_order_relaxed);
    attempts_.store(attempts, std::memory_order_relaxed);
    failed_.store(failed, std::memory_order_relaxed);
    restarts_.store(restarts, std::memory_order_relaxed);
    errno_.store(last_errno, std::memory_order_relaxed);
  }
  // The reader is waiting for the sensor's device lock (single_owner.hpp: another program, a tof_dump on the bench, reads the sensor): it is not
  // read, and the reader tries the lock again (tof_read_loop.hpp set_gate). Shown as absent, with that reason, until the lock is taken.
  void set_held_elsewhere(bool h) { held_elsewhere_.store(h, std::memory_order_release); }
  bool held_elsewhere() const { return held_elsewhere_.load(std::memory_order_acquire); }
  // The same wait, because slam_tof_dev names no device node (the sensor's USB adapter is not plugged in, rover-bot#143).
  void set_no_device(bool n) { no_device_.store(n, std::memory_order_release); }
  bool no_device() const { return no_device_.load(std::memory_order_acquire); }
  bool expected() const { return expected_.load(std::memory_order_acquire); }
  std::uint64_t frames() const { return frames_.load(std::memory_order_relaxed); }
  std::int64_t last_ns() const { return last_ns_.load(std::memory_order_acquire); }
  State state(std::int64_t now_ns, std::int64_t window_ns) const {
    if (!expected()) return State::kOff;
    if (frames() == 0) return State::kAbsent;
    return now_ns - last_ns() <= window_ns ? State::kOn : State::kLost;
  }
  bool fresh(std::int64_t now_ns, std::int64_t window_ns) const { return state(now_ns, window_ns) == State::kOn; }
  // The short reason for MapStatus.sensors ("" when there is nothing to add).
  void reason(std::int64_t now_ns, std::int64_t window_ns, char* buf, std::size_t cap) const {
    buf[0] = '\0';
    switch (state(now_ns, window_ns)) {
      case State::kAbsent:
        if (no_device()) std::snprintf(buf, cap, "its bus (slam_tof_dev) is not there");
        else if (held_elsewhere()) std::snprintf(buf, cap, "the device is in use by another program (tof_dump?)");
        else std::snprintf(buf, cap, "no ranging frame yet (failed starts %llu)", static_cast<unsigned long long>(failed_.load(std::memory_order_relaxed)));
        break;
      case State::kLost:
        std::snprintf(buf, cap, "no frame for %.1f s", static_cast<double>(now_ns - last_ns()) / 1e9);
        break;
      default:
        break;
    }
  }
  // The state in words, for the start-up line, the recording's meta, the summary and MapStatus.
  void words(std::int64_t now_ns, std::int64_t window_ns, char* buf, std::size_t cap) const {
    const unsigned long long att = attempts_.load(std::memory_order_relaxed), fail = failed_.load(std::memory_order_relaxed),
                             rst = restarts_.load(std::memory_order_relaxed);
    switch (state(now_ns, window_ns)) {
      case State::kOff:
        std::snprintf(buf, cap, "ToF off");
        break;
      case State::kAbsent:
        if (no_device()) std::snprintf(buf, cap, "ToF absent: its bus (slam_tof_dev) is not there: looked for again every few seconds");
        else if (held_elsewhere()) std::snprintf(buf, cap, "ToF absent: the device is in use by another program (tof_dump?): not read, its lock is tried again");
        else std::snprintf(buf, cap, "ToF absent: no ranging frame yet (starts %llu, failed %llu, last errno %d)", att, fail, errno_.load(std::memory_order_relaxed));
        break;
      case State::kOn:
        std::snprintf(buf, cap, "ToF on (%llu frames, restarts %llu)", static_cast<unsigned long long>(frames()), rst);
        break;
      case State::kLost:
        std::snprintf(buf, cap, "ToF FAILED: no frame for %.1f s (restarts %llu, failed starts %llu)", static_cast<double>(now_ns - last_ns()) / 1e9, rst, fail);
        break;
    }
  }

 private:
  std::atomic<bool> expected_{false}, running_{false}, held_elsewhere_{false}, no_device_{false};
  std::atomic<std::uint64_t> frames_{0}, attempts_{0}, failed_{0}, restarts_{0};
  std::atomic<std::int64_t> first_ns_{0}, last_ns_{0};
  std::atomic<int> errno_{0};
};

// ---- the camera (rover-bot#240 gap 7) ----
//
// Which of rovercam's frames are LIVE. rovercam numbers its frames (X-Frame-Seq, counted within its instance, X-Stream-Id) and stamps each with
// its sensor time (X-Sensor-Boot-Ns, the boot clock). A frame that is not newer than the last one taken is REPEATED: the same picture again (a
// reconnect served the newest frame it already had, a server that re-serves its buffer), or an older one out of order. "Newer" is decided by the
// number alone when the frame has a number and a stream id (rovercam's and the twin's do); by the sensor time only when it has none, and then
// against the last sensor time taken, which is never later than that frame's arrival (one frame stamped in the future must not make every frame
// after it a "repeat"). A NEWER frame whose sensor time is more than stale_ns before its arrival is STALE. Neither is used as live: roverslam
// does not record it, decode it or give it to the core (so the pose, the map and the stops never take an old picture for the present, and a
// replay of the recording is what the run used); each is counted and said (CameraPresence). A new stream (rovercam started again) starts the
// numbering over. A frame with no sensor time cannot be judged stale and passes as live (its time is its arrival). rovercam leaves
// X-Sensor-Boot-Ns out when the stamp is not believable, among others when it is over 2 s before the frame's arrival (pi/capture_stamps.hpp
// kMaxAgeNs): such a frame, possibly an old one, is NOT caught here; frames_without_sensor_time counts them, and the summary's camera_state says how
// many. One thread (the frame thread). PLAIN LOGIC.
class CameraFrameGate {
 public:
  enum class Verdict { kLive, kRepeated, kStale };

  explicit CameraFrameGate(std::int64_t stale_ns = 1000000000) : stale_ns_(stale_ns) {}

  // seq, stream: X-Frame-Seq and X-Stream-Id (0: absent); sensor_ns: X-Sensor-Boot-Ns (-1: absent); arrival_ns: when it arrived (the boot clock).
  Verdict judge(std::uint64_t seq, std::uint64_t stream, std::int64_t sensor_ns, std::int64_t arrival_ns) {
    const bool numbered = stream != 0 && seq != 0;
    if (have_ && stream == last_stream_) {
      if (numbered && last_seq_ != 0) {
        if (seq <= last_seq_) return Verdict::kRepeated;  // (the number alone decides)
      } else if (sensor_ns >= 0 && last_sensor_ns_ >= 0 && sensor_ns <= last_sensor_ns_) {
        return Verdict::kRepeated;
      }
    } else {  // the first frame, or a new instance of the server: its numbering starts over
      last_seq_ = 0;
      last_sensor_ns_ = -1;
    }
    have_ = true;
    last_stream_ = stream;
    if (seq != 0) last_seq_ = seq;
    if (sensor_ns >= 0) last_sensor_ns_ = sensor_ns < arrival_ns ? sensor_ns : arrival_ns;  // (never later than its arrival)
    if (sensor_ns >= 0 && arrival_ns - sensor_ns > stale_ns_) return Verdict::kStale;
    return Verdict::kLive;
  }
  std::int64_t stale_ns() const { return stale_ns_; }

 private:
  std::int64_t stale_ns_;
  bool have_ = false;
  std::uint64_t last_seq_ = 0, last_stream_ = 0;
  std::int64_t last_sensor_ns_ = -1;
};

// Whether the camera is there and working, for the summary and MapStatus (robo-control#205: the camera's entry). "On": a live frame within the
// window (measured from the frame's own time). "Absent": no frame of any kind has come. "Failed": frames came once but none is live now, with the
// reason: they stopped, or what comes is stale or repeated. Written by the frame thread, read by anyone. Lock free.
class CameraPresence {
 public:
  enum class State { kOff, kAbsent, kOn, kFailed };

  void set_expected(bool e) { expected_.store(e, std::memory_order_release); }
  // A live frame: `frame_ns` its own time (the sensor's, else its arrival), `now_ns` its arrival; a time after the arrival counts as the arrival.
  void note_live(std::int64_t now_ns, std::int64_t frame_ns) {
    const std::int64_t t = frame_ns > 0 && frame_ns <= now_ns ? frame_ns : now_ns;
    if (t > last_live_ns_.load(std::memory_order_relaxed)) last_live_ns_.store(t, std::memory_order_release);  // (the time first: a reader that sees the count sees it)
    live_.fetch_add(1, std::memory_order_release);
  }
  void note_repeated(std::int64_t now_ns) {
    repeated_.fetch_add(1, std::memory_order_relaxed);
    last_bad_kind_.store(1, std::memory_order_relaxed);
    last_bad_ns_.store(now_ns, std::memory_order_release);
  }
  void note_stale(std::int64_t now_ns, std::int64_t age_ns) {
    stale_.fetch_add(1, std::memory_order_relaxed);
    last_age_ns_.store(age_ns, std::memory_order_relaxed);
    last_bad_kind_.store(2, std::memory_order_relaxed);
    last_bad_ns_.store(now_ns, std::memory_order_release);
  }
  bool expected() const { return expected_.load(std::memory_order_acquire); }
  std::uint64_t live() const { return live_.load(std::memory_order_acquire); }
  std::uint64_t repeated() const { return repeated_.load(std::memory_order_relaxed); }
  std::uint64_t stale() const { return stale_.load(std::memory_order_relaxed); }
  std::int64_t last_live_ns() const { return last_live_ns_.load(std::memory_order_acquire); }

  State state(std::int64_t now_ns, std::int64_t window_ns) const {
    if (!expected()) return State::kOff;
    if (live() > 0 && now_ns - last_live_ns() <= window_ns) return State::kOn;
    if (live() == 0 && repeated() == 0 && stale() == 0) return State::kAbsent;
    return State::kFailed;
  }
  bool fresh(std::int64_t now_ns, std::int64_t window_ns) const { return state(now_ns, window_ns) == State::kOn; }

  // The short reason for MapStatus.sensors ("" when there is nothing to add).
  void reason(std::int64_t now_ns, std::int64_t window_ns, char* buf, std::size_t cap) const {
    buf[0] = '\0';
    switch (state(now_ns, window_ns)) {
      case State::kAbsent:
        std::snprintf(buf, cap, "no frame yet");
        break;
      case State::kFailed: {
        const bool bad_lately = now_ns - last_bad_ns_.load(std::memory_order_acquire) <= window_ns && (repeated() > 0 || stale() > 0);
        if (bad_lately && last_bad_kind_.load(std::memory_order_relaxed) == 2) {
          std::snprintf(buf, cap, "frames stale: %.1f s old on arrival", static_cast<double>(last_age_ns_.load(std::memory_order_relaxed)) / 1e9);
        } else if (bad_lately) {
          std::snprintf(buf, cap, "frames repeated: not newer than the last");
        } else if (live() == 0) {
          std::snprintf(buf, cap, "no live frame");
        } else {
          std::snprintf(buf, cap, "no frame for %.1f s", static_cast<double>(now_ns - last_live_ns()) / 1e9);
        }
        break;
      }
      default:
        break;
    }
  }
  // The state in words, for the summary and the recording's meta.
  void words(std::int64_t now_ns, std::int64_t window_ns, char* buf, std::size_t cap) const {
    const unsigned long long n = live(), rep = repeated(), st = stale();
    char why[96];
    reason(now_ns, window_ns, why, sizeof why);
    switch (state(now_ns, window_ns)) {
      case State::kOff:
        std::snprintf(buf, cap, "camera off");
        break;
      case State::kAbsent:
        std::snprintf(buf, cap, "camera absent: %s", why);
        break;
      case State::kOn:
        std::snprintf(buf, cap, "camera on (%llu live frames, %llu stale, %llu repeated: not used)", n, st, rep);
        break;
      case State::kFailed:
        std::snprintf(buf, cap, "camera FAILED: %s (%llu live frames, %llu stale, %llu repeated: not used)", why, n, st, rep);
        break;
    }
  }

 private:
  std::atomic<bool> expected_{false};
  std::atomic<std::uint64_t> live_{0}, repeated_{0}, stale_{0};
  std::atomic<std::int64_t> last_live_ns_{0}, last_bad_ns_{0}, last_age_ns_{0};
  std::atomic<int> last_bad_kind_{0};  // 1 repeated, 2 stale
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
