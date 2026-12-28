// Host test of roverslam's time-of-flight reader (rover-bot#228, docs/2026-12-15-tof-in-roverslam.md): the loop (pi/slam/tof_read_loop.hpp)
// over the real reader, platform layer and ST's driver (pi/tof/tof_source.hpp), on the simulated sensor (pi/tof/sim_sensor.hpp, virtual
// time: the loop's sleeps advance it). What is checked:
//   * frames reach the sink at the ranging rate, after the start delay, and the sensor's ranging is stopped at the end;
//   * the bus as the IMU sees it: no transaction longer than one chunk, a pause after every one, so the longest the IMU can wait is one
//     chunk (a third of a frame read), the firmware upload included; without the pause the upload holds the bus for seconds;
//   * a missing sensor: tried again with backoff, logged at the 1st, 2nd, 4th... failure, ranging once it is there;
//   * bus errors while ranging: one restart, logged, and frames again;
//   * a stop in the middle of the firmware upload: nothing more goes on the bus, the loop returns, no stop command to a sensor that never ranged.
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "sim_sensor.hpp"
#include "tof_source.hpp"

namespace {

using namespace rover::tof;
using rover::slam::TofLoopConfig;
using rover::slam::TofReadLoop;

constexpr std::int64_t kMs = 1000000;
constexpr std::int64_t kS = 1000000000;

int failures = 0;

void check(bool ok, const char* what, long long got = 0, long long want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %lld, want %lld)\n", what, got, want);
    ++failures;
  }
}

// Between the shared bus and the simulated sensor: logs every transaction's start, end and size on the virtual clock, and calls `hook`
// after each one and after each sleep (where a test changes the world: a fault, a stop).
class Tap final : public Transport {
 public:
  struct Txn {
    std::int64_t t0, t1;
    std::size_t n;
  };
  explicit Tap(SimSensor& s) : s_(s) {}
  std::size_t max_transfer() const override { return s_.max_transfer(); }
  std::int64_t now_ns() override { return s_.now_ns(); }
  void sleep_ms(std::uint32_t ms) override {
    s_.sleep_ms(ms);
    if (hook) hook();
  }
  int write(std::uint16_t reg, const std::uint8_t* d, std::size_t n) override {
    const std::int64_t t0 = s_.now_ns();
    const int e = gone ? ENODEV : s_.write(reg, d, n);
    log.push_back(Txn{t0, s_.now_ns(), n});
    if (hook) hook();
    return e;
  }
  int read(std::uint16_t reg, std::uint8_t* d, std::size_t n) override {
    const std::int64_t t0 = s_.now_ns();
    const int e = gone ? ENODEV : s_.read(reg, d, n);
    log.push_back(Txn{t0, s_.now_ns(), n});
    if (hook) hook();
    return e;
  }
  std::vector<Txn> log;
  std::function<void()> hook;
  bool gone = false;  // the bus itself is not there (an unplugged USB adapter): ENODEV, the sensor untouched

 private:
  SimSensor& s_;
};

// One loop over the simulated sensor until the stop flag; the world changes through `at` (called with the virtual time).
struct Rig {
  SimSensor sim;
  Tap tap{sim};
  std::atomic<bool> stop{false};
  std::vector<std::string> log;
  std::vector<std::pair<std::int64_t, std::string>> timed_log;
  std::vector<rover::slam::TofFrame> frames;
  std::function<void(std::int64_t)> at;
  TofReadLoop::Gate gate;               // the device lock, when a test has one (set_gate)
  std::function<bool()> absent;         // whether a refusal of the gate means that there is no such bus
  rover::slam::TofPresence presence;    // what the loop publishes

  void run(std::uint32_t yield_ms, std::int64_t start_delay_ns, int hz = 5) {
    Config cfg;
    cfg.hz = hz;
    tap.hook = [this] {
      if (at) at(sim.now_ns());
    };
    Vl53l8cxSource src(tap, cfg, 128, yield_ms, "the simulated bus at 0x29", [this](std::int64_t t) {
      sim.advance_to(t);
      if (at) at(sim.now_ns());
    });
    TofLoopConfig lc;
    lc.start_delay_ns = start_delay_ns;
    TofReadLoop loop(&src, lc, [this](const std::string& l) {
      log.push_back(l);
      timed_log.emplace_back(sim.now_ns(), l);
    });
    presence.set_expected(true);
    loop.set_presence(&presence);
    if (gate) loop.set_gate(gate, 5 * kS, absent);
    loop.run(stop, [this](const rover::slam::TofFrame& f) {
      frames.push_back(f);
      presence.note_frame(sim.now_ns(), static_cast<std::int64_t>(f.boot_ns));  // what Slam::push_tof does
    });
    counts = loop.counts();
    delivered = loop.delivered();
    refused = src.bus().refused();
  }
  std::size_t lines_with(const char* s) const {
    return static_cast<std::size_t>(std::count_if(log.begin(), log.end(), [s](const std::string& l) { return l.find(s) != std::string::npos; }));
  }
  rover::slam::TofReaderCounts counts;
  std::uint64_t delivered = 0;
  std::uint64_t refused = 0;
};

// The longest stretch the bus is held with less than `gap` between transactions: what an IMU poll that arrives at its start waits.
std::int64_t longest_hold(const std::vector<Tap::Txn>& log, std::int64_t gap) {
  std::int64_t best = 0, begin = 0, end = -1;
  for (const Tap::Txn& t : log) {
    if (t.t0 - end >= gap) begin = t.t0;
    end = t.t1;
    best = std::max(best, end - begin);
  }
  return best;
}

void test_frames_and_the_bus() {
  Rig r;
  r.at = [&r](std::int64_t t) {
    if (t >= 30 * kS) r.stop = true;
  };
  r.run(1, 2 * kS);
  check(r.counts.attempts == 1 && r.counts.failed_attempts == 0, "one start", static_cast<long long>(r.counts.attempts), 1);
  check(!r.tap.log.empty() && r.tap.log.front().t0 >= 2 * kS, "nothing on the bus before the start delay", r.tap.log.empty() ? 0 : r.tap.log.front().t0 / kMs, 2000);
  // At the ranging rate from the first frame to the last, none lost, no gap over a period and a poll (the pauses do not slow the reads).
  const std::int64_t ranging_at = 2 * kS + r.counts.last_start_ns;
  check(r.frames.size() > 50, "frames came", static_cast<long long>(r.frames.size()), 100);
  if (r.frames.size() > 50) {
    const double span_s = static_cast<double>(r.frames.back().boot_ns - r.frames.front().boot_ns) / 1e9;
    const double hz = static_cast<double>(r.frames.size() - 1) / span_s;
    check(hz > 4.95 && hz < 5.05, "frames at 5 Hz", static_cast<long long>(hz * 100), 500);
    check(static_cast<std::int64_t>(r.frames.front().boot_ns) < ranging_at + 1500 * kMs, "the first frame within 1.5 s of ranging",
          (static_cast<std::int64_t>(r.frames.front().boot_ns) - ranging_at) / kMs, 1500);
    check(r.counts.frames_lost == 0 && r.counts.max_frame_gap_ns < 215 * kMs, "none lost, no gap over a period and a poll",
          r.counts.max_frame_gap_ns / kMs, 200);
  }
  check(r.delivered == r.frames.size() && r.counts.frames == r.frames.size(), "every frame the reader made reached the sink");
  check(!r.frames.empty() && r.frames.back().side == 8, "8x8 frames");
  check(r.lines_with("ranging (start 1") == 1, "the start is logged once");
  check(r.lines_with("stopped the sensor's ranging") == 1 && !r.sim.ranging() && r.sim.stopped_sessions() == 1, "at the stop the sensor stops ranging");
  check(r.counts.bus_errors == 0 && r.counts.restarts == 0, "no error, no restart");
  check(r.sim.firmware_complete(), "the firmware went over whole, in chunks");

  // The bus as the IMU sees it.
  std::size_t longest = 0;
  std::int64_t longest_txn = 0, min_gap = 1000 * kS;
  for (std::size_t i = 0; i < r.tap.log.size(); ++i) {
    longest = std::max(longest, r.tap.log[i].n);
    longest_txn = std::max(longest_txn, r.tap.log[i].t1 - r.tap.log[i].t0);
    if (i > 0) min_gap = std::min(min_gap, r.tap.log[i].t0 - r.tap.log[i - 1].t1);
  }
  const std::int64_t frame_read = static_cast<std::int64_t>(wire_bits_read(452)) * 6700;
  check(longest <= 128, "no transaction over 128 bytes", static_cast<long long>(longest), 128);
  check(min_gap >= 1 * kMs, "a pause of 1 ms after every transaction, for the IMU", min_gap / 1000, 1000);
  check(longest_hold(r.tap.log, 500000) == longest_txn, "the longest the bus is held is one transaction", longest_hold(r.tap.log, 500000) / 1000, longest_txn / 1000);
  check(longest_txn < 9 * kMs && 3 * longest_txn < frame_read + kMs, "one transaction: under 9 ms, a third of a frame read",
        longest_txn / 1000, frame_read / 3000);
  std::printf("  %zu frames (%.2f to %.2f s, lost %llu, longest gap %.0f ms); the start took %.2f s; the longest transaction %.1f ms (a frame read %.1f ms whole); %zu transactions\n",
              r.frames.size(), r.frames.empty() ? 0.0 : static_cast<double>(r.frames.front().boot_ns) / 1e9,
              r.frames.empty() ? 0.0 : static_cast<double>(r.frames.back().boot_ns) / 1e9, static_cast<unsigned long long>(r.counts.frames_lost),
              static_cast<double>(r.counts.max_frame_gap_ns) / 1e6, static_cast<double>(r.counts.last_start_ns) / 1e9,
              static_cast<double>(longest_txn) / 1e6, static_cast<double>(frame_read) / 1e6, r.tap.log.size());
}

// Without the pause the transactions go out back to back: the firmware upload alone holds the bus for seconds. (What the pause is for.)
void test_without_the_pause() {
  Rig r;
  r.at = [&r](std::int64_t t) {
    if (t >= 12 * kS) r.stop = true;
  };
  r.run(0, 0);
  const std::int64_t held = longest_hold(r.tap.log, 500000);
  check(held > 1 * kS, "no pause: the upload holds the bus over a second", held / kMs, 1000);
  check(r.counts.frames > 0, "no pause: frames all the same");
}

void test_missing_sensor() {
  Rig r;
  r.sim.unplug(true);
  r.at = [&r](std::int64_t t) {
    if (t >= 60 * kS) r.sim.unplug(false);
    if (t >= 90 * kS) r.stop = true;
  };
  r.run(1, 2 * kS);
  // 0.2 s doubling to 5 s: about 16 tries in the first minute.
  check(r.counts.failed_attempts >= 8 && r.counts.failed_attempts <= 25, "missing: tried again, backing off", static_cast<long long>(r.counts.failed_attempts), 16);
  const std::size_t fail_lines = r.lines_with("did not start");
  check(fail_lines >= 3 && fail_lines <= 6, "missing: logged at the 1st, 2nd, 4th, 8th... failure, not each", static_cast<long long>(fail_lines), 5);
  check(r.lines_with("did not start (failed starts 1 of 1; last errno") == 1, "missing: the first failure says why (errno)");
  check(r.lines_with("ranging (start") == 1, "plugged in: ranging, logged");
  check(!r.frames.empty(), "plugged in: frames", static_cast<long long>(r.frames.size()), 100);
  bool none_early = true;
  for (const auto& tl : r.timed_log)
    if (tl.first < 60 * kS && tl.second.find("ranging (") != std::string::npos) none_early = false;
  check(none_early, "missing: no frame and no ranging while unplugged");
}

void test_bus_errors_while_ranging() {
  Rig r;
  bool injected = false;
  r.at = [&](std::int64_t t) {
    if (t >= 20 * kS && !injected) {
      injected = true;
      r.sim.fail_next(5);
    }
    if (t >= 40 * kS) r.stop = true;
  };
  r.run(1, 0);
  check(r.counts.restarts == 1, "bus errors: one restart", static_cast<long long>(r.counts.restarts), 1);
  check(r.lines_with("stopped answering while ranging (restart 1") == 1, "bus errors: the restart is logged");
  check(r.lines_with("ranging (start") == 2, "bus errors: ranging again, logged");
  std::size_t after = 0;
  for (const auto& f : r.frames)
    if (static_cast<std::int64_t>(f.boot_ns) > 30 * kS) ++after;
  check(after > 30, "bus errors: frames again", static_cast<long long>(after), 50);
}

// rover-bot#240 gap 9: a sensor that sends only corrupted frames is started over and the loop says so: the bad frames at the 1st, 2nd,
// 4th..., and each restart with its reason. Once the frames are good again, it ranges.
void test_only_bad_frames() {
  Rig r;
  bool bad = false, good = false;
  r.at = [&](std::int64_t t) {
    if (t >= 20 * kS && !bad) {
      bad = true;
      r.sim.corrupt_frames(1000000);
    }
    if (t >= 40 * kS && !good) {
      good = true;
      r.sim.corrupt_frames(0);
    }
    if (t >= 70 * kS) r.stop = true;
  };
  r.run(1, 0);
  check(r.counts.bad_frame_restarts >= 1 && r.counts.restarts == r.counts.bad_frame_restarts, "bad frames: started over, for bad frames",
        static_cast<long long>(r.counts.bad_frame_restarts), 1);
  check(r.counts.corrupted > 3, "bad frames: they came", static_cast<long long>(r.counts.corrupted), 10);
  check(r.lines_with("sent only bad frames while ranging (restart 1;") == 1, "bad frames: the first restart is logged with its reason");
  check(r.lines_with("stopped answering") == 0, "bad frames: not called a silence");
  const std::size_t bad_lines = r.lines_with("dropped a bad frame");
  check(bad_lines >= 2 && bad_lines <= 8, "bad frames: logged at the 1st, 2nd, 4th... not each", static_cast<long long>(bad_lines), 5);
  check(r.lines_with("dropped a bad frame (corrupted 1, refused 0 so far") == 1, "bad frames: the first one is logged");
  std::size_t after = 0;
  for (const auto& f : r.frames)
    if (static_cast<std::int64_t>(f.boot_ns) > 55 * kS) ++after;
  check(after > 30, "bad frames: good frames again", static_cast<long long>(after), 50);
  check(r.lines_with("for bad frames ") == 1, "bad frames: the summary counts the restarts for bad frames");
}

// The review of PR #263: a sensor whose device lock another program holds when roverslam starts (a tof_dump) is not touched, shows as absent "in
// use by another program", and the lock is tried again every 5 s: once it is free, the sensor is started and read. Stopped while it is held: no
// bus traffic at all.
void test_device_held_elsewhere() {
  Rig r;
  bool free = false;
  char reason_held[80] = {0}, words_held[200] = {0};
  bool bus_while_held = false;
  r.gate = [&](std::string* why) {
    if (free) return true;
    *why = "/dev/i2c-3 at 0x29 is in use by another program: roverslam (...), imu_dump or tof_dump";
    return false;
  };
  r.at = [&](std::int64_t t) {
    if (t >= 12 * kS && reason_held[0] == '\0') {
      r.presence.reason(t, kS, reason_held, sizeof reason_held);
      r.presence.words(t, kS, words_held, sizeof words_held);
      bus_while_held = !r.tap.log.empty();
    }
    if (t >= 31 * kS) free = true;
    if (t >= 70 * kS) r.stop = true;
  };
  r.run(1, 2 * kS);
  check(!bus_while_held, "held elsewhere: nothing on the bus while the lock is held");
  check(std::strcmp(reason_held, "the device is in use by another program (tof_dump?)") == 0, "held elsewhere: MapStatus's reason says so");
  check(std::strstr(words_held, "ToF absent: the device is in use by another program") != nullptr, "held elsewhere: absent, in words");
  check(r.lines_with("not read: /dev/i2c-3 at 0x29 is in use by another program") >= 2 && r.lines_with("not read: ") <= 4,
        "held elsewhere: logged at the 1st, 2nd, 4th... try", static_cast<long long>(r.lines_with("not read: ")), 3);
  // Tried at 2 s (after the start delay), 7, 12, 17, 22 and 27 s while held; free at the try at 32 s.
  check(r.lines_with("the sensor's device is free now (after 6 tries)") == 1, "held elsewhere: free after 6 tries (2 s, then every 5 s), logged");
  check(!r.frames.empty() && static_cast<std::int64_t>(r.frames.front().boot_ns) > 32 * kS, "held elsewhere: frames once it is free, not before");
  check(!r.presence.held_elsewhere() && r.presence.state(r.sim.now_ns(), kS) == rover::slam::TofPresence::State::kOn, "held elsewhere: on once read");

  Rig s;  // stopped while still held
  s.gate = [](std::string* why) {
    *why = "held";
    return false;
  };
  s.at = [&s](std::int64_t t) {
    if (t >= 12 * kS) s.stop = true;
  };
  s.run(1, 2 * kS);
  check(s.tap.log.empty() && s.frames.empty() && s.lines_with("stopped before the sensor's device was free") == 1,
        "held to the stop: nothing on the bus, and said");
}

// rover-bot#143, option C: the sensor's bus is a USB adapter that is not plugged in when roverslam starts. Absent, with that reason and not
// "in use by another program"; nothing touched; read once the adapter is there. And an adapter that drops off while the sensor ranges: the
// log says the bus is gone, and frames come again when it is back.
void test_no_such_bus() {
  Rig r;
  bool there = false;
  char reason[80] = {0}, words[200] = {0};
  bool touched = false;
  r.gate = [&](std::string* why) {
    if (!there) *why = "/dev/i2c-tof is not there";
    return there;
  };
  r.absent = [&] { return !there; };
  r.at = [&](std::int64_t t) {
    if (t >= 12 * kS && reason[0] == '\0') {
      r.presence.reason(t, kS, reason, sizeof reason);
      r.presence.words(t, kS, words, sizeof words);
      touched = !r.tap.log.empty();
    }
    if (t >= 16 * kS) there = true;
    r.tap.gone = t >= 40 * kS && t < 60 * kS;
    if (t >= 80 * kS) r.stop = true;
  };
  r.run(0, 0);
  check(!touched, "no such bus: nothing touched");
  check(std::strcmp(reason, "its bus (slam_tof_dev) is not there") == 0, "no such bus: MapStatus's reason");
  check(std::strstr(words, "ToF absent: its bus (slam_tof_dev) is not there") != nullptr, "no such bus: absent, in words");
  check(r.lines_with("not read: /dev/i2c-tof is not there") >= 2, "no such bus: logged");
  check(!r.presence.no_device() && !r.presence.held_elsewhere(), "no such bus: the reasons are cleared once it is there");
  check(r.lines_with("last errno 19 No such device (its bus is gone: a USB adapter unplugged?)") >= 2, "unplugged while ranging: the log says the bus is gone",
        static_cast<long long>(r.lines_with("its bus is gone")), 2);
  std::size_t early = 0, during = 0, late = 0;
  for (const auto& f : r.frames) {
    const std::int64_t t = static_cast<std::int64_t>(f.boot_ns);
    ++(t < 40 * kS ? early : t < 60 * kS ? during : late);
  }
  check(early > 20 && during == 0 && late > 20, "frames before, none while unplugged, and again after", static_cast<long long>(late), 20);
}

void test_stop_inside_the_upload() {
  Rig r;
  std::int64_t stopped_at = 0;
  r.at = [&](std::int64_t t) {
    if (t >= 3 * kS && !r.stop) {
      r.stop = true;
      stopped_at = t;
    }
  };
  r.run(1, 1 * kS);
  check(r.sim.firmware_bytes_received() > 0 && r.sim.firmware_bytes_received() < kFirmwareBytes, "stop: it came in the middle of the upload",
        static_cast<long long>(r.sim.firmware_bytes_received()), static_cast<long long>(kFirmwareBytes));
  check(!r.tap.log.empty() && r.tap.log.back().t0 <= stopped_at, "stop: nothing more went on the bus");
  check(r.refused >= 1, "stop: the shared bus refused the driver's next call", static_cast<long long>(r.refused), 1);
  check(r.sim.now_ns() - stopped_at < 100 * kMs, "stop: the loop returned at once (virtual time)", (r.sim.now_ns() - stopped_at) / kMs, 0);
  check(r.frames.empty() && !r.sim.ranging() && r.sim.stopped_sessions() == 0, "stop: no frame, no stop command to a sensor that never ranged");
}

}  // namespace

int main() {
  test_frames_and_the_bus();
  test_without_the_pause();
  test_missing_sensor();
  test_bus_errors_while_ranging();
  test_only_bad_frames();
  test_device_held_elsewhere();
  test_no_such_bus();
  test_stop_inside_the_upload();
  if (failures != 0) {
    std::fprintf(stderr, "pi/tof/tof_source: %d failed\n", failures);
    return 1;
  }
  std::printf("pi/tof/tof_source: ok\n");
  return 0;
}
