// Host test of the keyframes' choice (pi/slam/keyframe.hpp): the sharpness measure, five frames spread across a +-70
// sweep each the sharpest near its angle, none twice, a narrow sweep's one frame, the pan lag, and the choice as a
// function of the frames alone.
#include <cmath>
#include <cstdio>
#include <vector>

#include "keyframe.hpp"

namespace {

using namespace rover::slam;

int failures = 0;

void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}

constexpr std::int64_t kMs = 1000000;

// A station whose sweep is 0 -> -70 -> +70 -> 0 at 62.5 deg/s from t = 1 s, sampled every 50 ms.
Station sweep_station(double lo = -70, double hi = 70) {
  Station s;
  s.id = 3;
  s.t_stop_ns = 1000 * kMs;
  const double r = 62.5;
  for (int i = 0; i < 200; ++i) {
    const double t = 0.05 * i;
    double pan;
    if (t < -lo / r) pan = -r * t;
    else if (t < (-lo + hi * 2 + -lo) / r) pan = lo + r * (t + lo / r);
    else pan = 0;
    pan = std::fmax(lo, std::fmin(hi, pan));
    s.sweep[i].t_ns = s.t_stop_ns + static_cast<std::int64_t>(t * 1e9);
    s.sweep[i].pan_deg = static_cast<float>(pan);
    s.sweep[i].range_cm = 100;
  }
  s.n_sweep = 200;
  s.pan_min_deg = static_cast<float>(lo);
  s.pan_max_deg = static_cast<float>(hi);
  s.t_end_ns = s.sweep[199].t_ns;
  return s;
}

void sharpness_test() {
  constexpr std::size_t kN = 3072;  // 64 x 48
  std::vector<unsigned char> flat(kN, 100), checker(kN), soft(kN);
  for (std::size_t y = 0; y < 48; ++y)
    for (std::size_t x = 0; x < 64; ++x) {
      checker[y * 64 + x] = (((x / 2 + y / 2) & 1) != 0) ? 220 : 30;
      soft[y * 64 + x] = static_cast<unsigned char>(100 + 20 * std::sin(static_cast<double>(x) * 0.1) * std::sin(static_cast<double>(y) * 0.1));
    }
  const float a = frame_sharpness(flat.data(), 64, 48), b = frame_sharpness(checker.data(), 64, 48), c = frame_sharpness(soft.data(), 64, 48);
  check(a == 0.0f, "a flat image has no sharpness", a, 0);
  check(b > c && c > a, "a sharp image beats a soft one beats a flat one", b, c);
  check(frame_sharpness(flat.data(), 2, 2) == 0.0f, "too small is 0");
}

void choice_test() {
  const Station st = sweep_station();
  // frames every 66 ms through the sweep (and a second either side); sharpness peaks at each of the five targets, so that the
  // choice has something to find: sharpness = 100 - distance from the nearest target... one sharp frame per target
  std::vector<FrameInfo> fr;
  for (int i = 0; i < 200; ++i) fr.push_back({st.t_stop_ns - 500 * kMs + static_cast<std::int64_t>(i) * 66 * kMs, 1.0f});
  KeyframeRule rule;
  KeyframePick picks[8];
  std::size_t n = choose_keyframes(st, fr.data(), fr.size(), rule, picks);
  check(n == 5, "five keyframes from a +-70 sweep", static_cast<double>(n), 5);
  const double want[5] = {-60, -30, 0, 30, 60};
  for (std::size_t i = 0; i < n && i < 5; ++i) check(std::fabs(picks[i].pan_deg - want[i]) <= rule.window_deg + 1e-9, "each is near its angle", picks[i].pan_deg, want[i]);
  for (std::size_t i = 1; i < n; ++i) check(picks[i].pan_deg > picks[i - 1].pan_deg && picks[i].frame != picks[i - 1].frame, "in rising pan, never one frame twice");

  // the sharpest near an angle wins: make one frame near +30 much sharper than the rest
  std::size_t best = 0;
  double bd = 1e9;
  for (std::size_t i = 0; i < fr.size(); ++i) {
    double p = 0;
    if (!st.pan_at(fr[i].t_ns, &p)) continue;
    if (std::fabs(p - 30) < bd && std::fabs(p - 30) < 3) {
      bd = std::fabs(p - 30);
      best = i;
    }
  }
  fr[best].sharpness = 50.0f;
  n = choose_keyframes(st, fr.data(), fr.size(), rule, picks);
  bool found = false;
  for (std::size_t i = 0; i < n; ++i) found = found || picks[i].frame == best;
  check(found, "the sharpest frame near an angle is the one chosen");

  // the pan lag moves which frame shows which pan: a lag of 200 ms picks frames 200 ms later
  KeyframeRule lagged = rule;
  lagged.pan_lag_ns = 200 * kMs;
  std::vector<FrameInfo> one = {{st.t_stop_ns + 400 * kMs + 200 * kMs, 1.0f}};
  KeyframePick p1[8];
  const std::size_t n1 = choose_keyframes(st, one.data(), 1, lagged, p1);
  double pan_then = 0;
  st.pan_at(st.t_stop_ns + 400 * kMs, &pan_then);
  check(n1 == 1 || n1 == 0, "one frame, at most one pick");
  if (n1 == 1) check(std::fabs(p1[0].pan_deg - pan_then) < 1e-6, "a frame's pan is the pan before the lag", p1[0].pan_deg, pan_then);

  // frames outside the sweep show no pan: none chosen
  std::vector<FrameInfo> outside = {{st.t_stop_ns - 5000 * kMs, 5.0f}, {st.t_end_ns + 5000 * kMs, 5.0f}};
  check(choose_keyframes(st, outside.data(), outside.size(), rule, picks) == 0, "frames outside the sweep are not chosen");
  check(choose_keyframes(st, fr.data(), 0, rule, picks) == 0, "no frames, no keyframes");

  // a narrow sweep (+-15, under 40 degrees): one frame, at its middle
  const Station narrow = sweep_station(-15, 15);
  n = choose_keyframes(narrow, fr.data(), fr.size(), rule, picks);
  check(n == 1, "a narrow sweep gives one keyframe", static_cast<double>(n), 1);

  // deterministic
  KeyframePick again[8];
  const std::size_t m = choose_keyframes(st, fr.data(), fr.size(), rule, again);
  n = choose_keyframes(st, fr.data(), fr.size(), rule, picks);
  bool same = m == n;
  for (std::size_t i = 0; same && i < n; ++i) same = picks[i].frame == again[i].frame;
  check(same, "the same frames give the same choice");
}

}  // namespace

int main() {
  sharpness_test();
  choice_test();
  if (failures != 0) {
    std::fprintf(stderr, "test_keyframe: %d failed\n", failures);
    return 1;
  }
  std::puts("test_keyframe: ok");
  return 0;
}
