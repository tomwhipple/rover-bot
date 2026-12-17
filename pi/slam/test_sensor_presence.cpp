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

// rover-bot#240 gap 10: a frame is as fresh as its own time, not its arrival. One read 1.5 s before it arrived (a queue, a stuck thread) does not
// make the sensor "on" with a 1 s window; one with no time, or a time after its arrival, counts from its arrival; an older frame after a newer one
// does not turn the clock back.
void test_the_time_of_flight_freshness() {
  TofPresence t;
  t.set_expected(true);
  t.note_frame(10 * kS, 10 * kS - 3 * kS / 2);
  check(t.state(10 * kS, kS) == TofPresence::State::kLost && !t.fresh(10 * kS, kS), "a frame 1.5 s old on arrival: not fresh in a 1 s window (lost)");
  char b[300];
  t.words(10 * kS, kS, b, sizeof b);
  check(std::strstr(b, "no frame for 1.5 s") != nullptr, "and the words count from the frame's own time");
  t.note_frame(11 * kS, 11 * kS - kS / 5);
  check(t.fresh(11 * kS, kS) && t.last_ns() == 11 * kS - kS / 5, "a frame 0.2 s old: fresh, and its own time is the one kept");
  check(!t.fresh(12 * kS - kS / 10, kS), "and it goes stale a window after its own time, not after its arrival");
  t.note_frame(12 * kS, 0);
  check(t.last_ns() == 12 * kS, "a frame with no time counts from its arrival");
  t.note_frame(13 * kS, 20 * kS);
  check(t.last_ns() == 13 * kS && !t.fresh(14 * kS + 1, kS), "a frame stamped after its arrival counts from its arrival (not fresh for ever)");
  t.note_frame(14 * kS, 12 * kS);
  check(t.last_ns() == 13 * kS, "an older frame after a newer one does not turn the clock back");
}

// rover-bot#240 gap 7: which frames are live (a repeated or stale one is not), and the camera's state from them.
void test_the_camera() {
  using V = CameraFrameGate::Verdict;
  CameraFrameGate g(kS);
  const std::uint64_t s1 = 1765600000123456ULL, s2 = s1 + 99;
  check(g.judge(10, s1, 100 * kS, 100 * kS + kS / 20) == V::kLive, "the first frame is live");
  check(g.judge(11, s1, 100 * kS + kS / 15, 100 * kS + kS / 10) == V::kLive, "the next one is live");
  check(g.judge(11, s1, 100 * kS + kS / 15, 100 * kS + kS / 5) == V::kRepeated, "the same number again: repeated");
  check(g.judge(9, s1, 100 * kS + kS / 5, 100 * kS + kS / 5) == V::kRepeated, "an older number in the same stream: repeated");
  check(g.judge(12, s1, 100 * kS + kS / 15, 100 * kS + kS / 4) == V::kLive, "a new number decides, whatever its sensor time: live");
  check(g.judge(13, s1, 101 * kS, 101 * kS + kS / 20) == V::kLive, "a newer frame after the repeats: live");
  check(g.judge(14, s1, 102 * kS, 103 * kS + kS / 2) == V::kStale, "a frame 1.5 s old on arrival: stale");
  check(g.judge(14, s1, 102 * kS, 103 * kS + kS / 2) == V::kRepeated, "and the same stale frame again: repeated");
  check(g.judge(15, s1, 104 * kS - kS / 100, 104 * kS) == V::kLive, "a prompt one after it: live");
  check(g.judge(1, s2, 104 * kS + kS / 10, 104 * kS + kS / 8) == V::kLive, "rovercam started again (a new stream): its numbering starts over, live");
  check(g.judge(2, s2, 104 * kS + kS / 5, 104 * kS + kS / 4) == V::kLive, "and goes on");
  CameraFrameGate bare(kS);  // no number, no stream, no sensor time: nothing to judge by
  check(bare.judge(0, 0, -1, 5 * kS) == V::kLive && bare.judge(0, 0, -1, 6 * kS) == V::kLive, "a frame with no number or sensor time: live");
  CameraFrameGate times(kS);  // sensor times only
  check(times.judge(0, 0, 5 * kS, 5 * kS) == V::kLive && times.judge(0, 0, 5 * kS, 5 * kS + 1) == V::kRepeated, "sensor times only: the same time is a repeat");
  // One frame stamped in the future (a clock that disagrees, a corrupt header) must not make every frame after it a repeat (the review of PR #263:
  // 197 of 197 dropped). Numbered: the number decides. Not numbered: the last time kept is never later than that frame's arrival.
  {
    CameraFrameGate num(kS);
    int live = 0;
    check(num.judge(1, s1, 10 * kS, 10 * kS) == V::kLive, "future stamp, numbered: the first frame");
    check(num.judge(2, s1, 1000 * kS, 10 * kS + kS / 15) == V::kLive, "future stamp, numbered: the frame stamped 990 s ahead is live by its number");
    for (int k = 3; k < 200; ++k) {
      const std::int64_t t = 10 * kS + k * (kS / 15);
      if (num.judge(static_cast<std::uint64_t>(k), s1, t - kS / 50, t) == V::kLive) ++live;
    }
    check(live == 197, "future stamp, numbered: every frame after it is live");
    CameraFrameGate unnum(kS);
    live = 0;
    check(unnum.judge(0, 0, 10 * kS, 10 * kS) == V::kLive && unnum.judge(0, 0, 1000 * kS, 10 * kS + kS / 15) == V::kLive,
          "future stamp, not numbered: the frame itself passes");
    for (int k = 3; k < 200; ++k) {
      const std::int64_t t = 10 * kS + k * (kS / 15);
      if (unnum.judge(0, 0, t - kS / 50, t) == V::kLive) ++live;
    }
    check(live == 197, "future stamp, not numbered: every frame after it is live (the kept time is its arrival, not its stamp)");
  }

  CameraPresence p;
  char b[300];
  check(p.state(5 * kS, kS) == CameraPresence::State::kOff, "not expected: off");
  p.set_expected(true);
  check(p.state(5 * kS, kS) == CameraPresence::State::kAbsent, "expected, no frame yet: absent");
  p.reason(5 * kS, kS, b, sizeof b);
  check(std::strcmp(b, "no frame yet") == 0, "absent: 'no frame yet'");
  p.note_live(6 * kS, 6 * kS - kS / 10);
  check(p.state(6 * kS, kS) == CameraPresence::State::kOn, "a live frame: on");
  p.words(6 * kS, kS, b, sizeof b);
  check(std::strstr(b, "camera on (1 live frames") != nullptr, "on: the words");
  check(p.state(7 * kS, kS) == CameraPresence::State::kFailed, "no live frame for over the window (from its own time): failed");
  p.reason(7 * kS, kS, b, sizeof b);
  check(std::strstr(b, "no frame for 1.1 s") != nullptr, "failed: no frame for how long");
  p.note_stale(7 * kS, 3 * kS / 2);
  p.reason(7 * kS, kS, b, sizeof b);
  check(std::strstr(b, "frames stale: 1.5 s old on arrival") != nullptr, "stale frames coming: failed, and says they are stale");
  p.note_repeated(7 * kS + kS / 10);
  p.words(7 * kS + kS / 10, kS, b, sizeof b);
  check(std::strstr(b, "camera FAILED: frames repeated: not newer than the last") != nullptr && std::strstr(b, "1 stale, 1 repeated") != nullptr,
        "repeated frames coming: failed, and the counts");
  p.reason(9 * kS, kS, b, sizeof b);
  check(std::strstr(b, "no frame for 3.1 s") != nullptr, "once nothing at all comes: no frame for how long");
  p.note_live(9 * kS, 9 * kS);
  check(p.state(9 * kS, kS) == CameraPresence::State::kOn, "live again: on");
  CameraPresence only_stale;
  only_stale.set_expected(true);
  only_stale.note_stale(3 * kS, 2 * kS);
  check(only_stale.state(3 * kS, kS) == CameraPresence::State::kFailed, "only stale frames from the start: failed, not absent");
  char m[65];
  only_stale.reason(3 * kS, kS, m, sizeof m);
  check(std::strlen(m) <= 64, "the reason fits MapStatus's 64 characters");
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
  test_the_time_of_flight_freshness();
  test_the_camera();
  test_bounded_call();
  if (failures != 0) {
    std::fprintf(stderr, "test_sensor_presence: %d failures\n", failures);
    return 1;
  }
  std::puts("test_sensor_presence: ok");
  return 0;
}
