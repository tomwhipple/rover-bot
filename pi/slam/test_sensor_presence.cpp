// Host test of pi/slam/sensor_presence.hpp (rover-bot#240): when a sensor counts as there, the words said about it, and a call that may never
// return, run with a deadline. No hardware, no OpenCV.
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>

#include "sensor_presence.hpp"
#include "tof_frame.hpp"

namespace {

using namespace rover::slam;
using rover::slam::TofFrame;

int failures = 0;
void check(bool ok, const char* what) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s\n", what);
    ++failures;
  }
}

constexpr std::int64_t kS = 1000000000;

void test_presence_and_verdicts() {
  ImuPresence p;
  GyroPolicy pol;
  pol.expected = true;
  pol.window_ns = 1500000000;
  check(!p.ever_seen() && !p.fresh(10 * kS, pol.window_ns), "nothing has answered: not seen, not fresh");
  check(judge_gyro(pol, &p, 10 * kS).mode == GyroMode::kNoGyroSilent, "an IMU configured and never heard: a no-gyro run (silent)");
  check(!judge_gyro(pol, &p, 10 * kS).refuse, "... which goes ahead by default");
  GyroPolicy req = pol;
  req.require = true;
  check(judge_gyro(req, &p, 10 * kS).refuse, "... and is refused with slam_require_imu");
  p.note(10 * kS);
  check(judge_gyro(pol, &p, 10 * kS + kS).mode == GyroMode::kGyro, "a report 1 s ago: the gyro is on");
  check(!judge_gyro(req, &p, 10 * kS + kS).refuse, "... and not refused when required");
  check(judge_gyro(pol, &p, 10 * kS + 2 * kS).mode == GyroMode::kGyroLost, "1.5 s of silence after a report: lost (seen in the service's lifetime)");
  check(!judge_gyro(pol, &p, 10 * kS + 2 * kS).refuse && judge_gyro(req, &p, 10 * kS + 2 * kS).refuse, "... refused only when required");
  GyroPolicy none;  // not expected: no IMU configured
  ImuPresence q;
  check(judge_gyro(none, &q, 5 * kS).mode == GyroMode::kNoGyroNotConfigured && !judge_gyro(none, &q, 5 * kS).refuse,
        "no IMU configured: a declared no-gyro run, never refused (nothing was promised)");
  check(judge_gyro(none, nullptr, 5 * kS).mode == GyroMode::kGyro, "nobody judging (no presence): the explorer's own rules stand");
  q.note(5 * kS);
  check(judge_gyro(none, &q, 5 * kS).mode == GyroMode::kGyro, "a gyro that answers is used even when none was configured (the twin's)");
}

// rover-bot#240 gap 4: "on" only after the first ranging frame; absent and failed say so, with the reader's counts.
void test_the_time_of_flight_sensor() {
  TofPresence t;
  char b[300];
  check(t.state(5 * kS, kS) == TofPresence::State::kOff && !t.fresh(5 * kS, kS), "no reader: off");
  t.set_expected(true);
  t.set_reader(false, 3, 2, 0, 110);  // three starts, two failed, errno 110 (timed out); the third is under way
  check(t.state(5 * kS, kS) == TofPresence::State::kAbsent && !t.fresh(5 * kS, kS), "a reader that has not given a frame: ABSENT, not on (the node opened, the start is under way)");
  t.words(5 * kS, kS, b, sizeof b);
  check(std::strstr(b, "ToF absent: no ranging frame yet") != nullptr && std::strstr(b, "starts 3") != nullptr && std::strstr(b, "failed 2") != nullptr &&
            std::strstr(b, "errno 110") != nullptr,
        "and says so with the counts");
  t.set_reader(true, 3, 2, 0, 110);
  check(t.state(5 * kS, kS) == TofPresence::State::kAbsent, "ranging without a frame yet is still not 'on'");
  t.note_frame(6 * kS);
  check(t.state(6 * kS + kS / 2, kS) == TofPresence::State::kOn && t.fresh(6 * kS + kS / 2, kS), "the first ranging frame makes it on");
  t.words(6 * kS, kS, b, sizeof b);
  check(std::strstr(b, "ToF on (1 frames") != nullptr, "and the words say on");
  check(t.state(7 * kS + 1, kS) == TofPresence::State::kLost, "no frame for over the window: lost");
  t.set_reader(false, 4, 2, 1, 5);
  t.words(9 * kS, kS, b, sizeof b);
  check(std::strstr(b, "ToF FAILED: no frame for 3.0 s") != nullptr && std::strstr(b, "restarts 1") != nullptr, "failed: how long, and the restarts");
}

void test_the_words() {
  GyroPolicy pol;
  pol.expected = true;
  pol.window_ns = 1500000000;
  char b[400];
  ImuPresence p;
  gyro_words(judge_gyro(pol, &p, 9 * kS), pol, 0, b, sizeof b, true);
  check(std::strstr(b, "imu absent: no report in 1.5 s") != nullptr && std::strstr(b, "NO GYRO") != nullptr, "silent: 'imu absent: no report in 1.5 s'");
  check(std::strstr(b, "imu on") == nullptr && std::strlen(b) <= 120, "never 'imu on'; the brief form fits MapStatus's 120 characters");
  gyro_words(judge_gyro(pol, &p, 9 * kS), pol, 0, b, sizeof b, false);
  check(std::strstr(b, "gyro heading hold") != nullptr && std::strstr(b, "tilt backstop") != nullptr && std::strstr(b, "turn limit") != nullptr,
        "the full form names the protections that are off");
  GyroPolicy req = pol;
  req.require = true;
  gyro_words(judge_gyro(req, &p, 9 * kS), req, 0, b, sizeof b, true);
  check(std::strstr(b, "slam_require_imu") != nullptr && std::strstr(b, "not started") != nullptr, "refused: says why");
  p.note(1 * kS);
  gyro_words(judge_gyro(pol, &p, 9 * kS), pol, 8 * kS, b, sizeof b, true);
  check(std::strstr(b, "gyro AWAY") != nullptr && std::strstr(b, "9 s") != nullptr, "seen then silent: AWAY, wheels held, ends after 9 s");
}

void test_bounded_call() {
  bool r = false;
  check(BoundedCall<bool>::run([] { return true; }, 2 * kS, &r) && r, "a call that returns: its result");
  // A call that does not return: the deadline ends the wait, on time, and the helper is left behind with state of its own.
  struct Gate {
    std::mutex mu;
    std::condition_variable cv;
    bool open = false;
  };
  auto gate = std::make_shared<Gate>();
  bool r2 = true;
  const auto t0 = std::chrono::steady_clock::now();
  const bool finished = BoundedCall<bool>::run(
      [gate] {
        std::unique_lock<std::mutex> lk(gate->mu);
        gate->cv.wait(lk, [&] { return gate->open; });
        return true;
      },
      200000000, &r2);
  const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  check(!finished, "a call that never returns: not finished at the deadline");
  check(took >= 0.19 && took < 1.0, "... and the wait ended at the deadline (0.2 s), not later");
  check(r2 == true, "... and the result was not touched");
  {
    std::lock_guard<std::mutex> lk(gate->mu);
    gate->open = true;
    gate->cv.notify_all();
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));  // the left-behind helper ends by itself, into its own shared state
}

// An asymmetric frame: zone (row r, column c) holds 100 r + c, so every zone is told apart and a mirror or a flip is plain.
void test_orient_tof() {
  const auto make = [](int side) {
    TofFrame f;
    f.side = static_cast<std::uint8_t>(side);
    for (int r = 0; r < side; ++r)
      for (int c = 0; c < side; ++c) {
        const std::size_t i = static_cast<std::size_t>(r * side + c);
        f.range_mm[i] = static_cast<std::uint16_t>(100 * r + c);
        f.sigma_mm[i] = static_cast<std::uint16_t>(10 + r);
        f.status[i] = static_cast<std::uint8_t>(c);
        f.valid[i] = static_cast<std::uint8_t>(c < side / 2 ? 1 : 0);  // valid on the left half only
      }
    return f;
  };
  TofFrame f = make(8);
  orient_tof(&f, false, false);
  check(f.range_mm[3] == 3 && f.range_mm[8] == 100, "no flip: untouched");
  orient_tof(&f, true, false);
  check(f.range_mm[0] == 7 && f.range_mm[7] == 0 && f.range_mm[8] == 107 && f.range_mm[63] == 700, "columns flipped: each row read right to left");
  check(f.valid[0] == 0 && f.valid[7] == 1 && f.status[0] == 7 && f.sigma_mm[8] == 11, "... and valid, status and sigma move with the zone (the left half's validity is now on the right)");
  orient_tof(&f, true, false);
  check(f.range_mm[0] == 0 && f.range_mm[63] == 707, "flipped twice: the frame as it was");
  TofFrame g = make(8);
  orient_tof(&g, false, true);
  check(g.range_mm[0] == 700 && g.range_mm[7] == 707 && g.range_mm[56] == 0, "rows flipped: the bottom row on top");
  TofFrame h = make(8);
  orient_tof(&h, true, true);
  check(h.range_mm[0] == 707 && h.range_mm[63] == 0, "both: a half turn");
  TofFrame s = make(4);
  orient_tof(&s, true, false);
  check(s.range_mm[0] == 3 && s.range_mm[3] == 0 && s.range_mm[4] == 103 && s.range_mm[15] == 300, "4 x 4: the same, over its own side");
  check(s.range_mm[16] == 0, "... and nothing is written past the 16 zones");
}

}  // namespace

int main() {
  test_orient_tof();
  test_presence_and_verdicts();
  test_the_words();
  test_the_time_of_flight_sensor();
  test_bounded_call();
  if (failures != 0) {
    std::fprintf(stderr, "test_sensor_presence: %d failures\n", failures);
    return 1;
  }
  std::puts("test_sensor_presence: ok");
  return 0;
}
