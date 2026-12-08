// Host test of the explorer (pi/slam/explorer.hpp) on a rover whose wheels are as unequal as the real one's on carpet
// (docs/2026-12-07-unequal-wheels.md): the right wheel's gain is 14 % under the left's and its deadband 0.3 V higher, the drive answers
// 17 ms late, a stalled body turns about its weak wheel, and the pose the explorer steers by is 15 frames a second and 0.08 s old
// (test_wheels.hpp: sim/wheel_model.py in C++, fitted to the 2026-12-07 recordings). Simulated time only: 1 ms steps of the plant, the
// explorer ticked every 5 ms, nothing reads a clock, so a run is the same each time.
//
// What it drives and what it holds the explorer to (the numbers are in the dated record):
//   * a 3 m straight leg, three ways of knowing the wheels (the filter's learned gains, its prior, a wrong learned pair): the heading
//     stays inside a band, the swing does not grow from the first half of the leg to the second, and no leg is turned again;
//   * pivots of +-30, +-90, +-135 degrees: each ends within a stated error of its heading, does not overshoot by more than a stated
//     angle, reverses its drive no more than a stated number of times, and does not start the leg more than a tolerance off;
//   * a start from rest: the heading does not move by more than a stated angle in the first second of a leg, and the rover is under way;
//   * the same on the matched wheels: nothing here may get worse there.
// With --table it prints the numbers (what the dated record quotes) and checks nothing.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "explorer.hpp"
#include "test_wheels.hpp"

namespace {

using namespace rover;
using namespace rover::slam;
using namespace rover::slam::testwheels;
namespace ew = rover::slam::explore_wire;

int failures = 0;
bool table_only = false, g_trace = false;
double g_noise_deg = 0, g_noise_dps = 0;  // set by a test for the runs it makes: the pose's heading and turn-rate noise (rms)
void check(bool ok, const char* what, double a = 0, double b = 0) {
  if (!ok && !table_only) {
    std::fprintf(stderr, "FAIL: %s (%.6g vs %.6g)\n", what, a, b);
    ++failures;
  }
}

constexpr double kDeg = 180.0 / kPi;
double wrap(double a) {
  while (a > kPi) a -= 2 * kPi;
  while (a <= -kPi) a += 2 * kPi;
  return a;
}

struct Sink : ExploreSink {
  int takes = 0, intents = 0, turn_agains = 0, breakaways = 0;
  double lin = 0, ang = 0, pan = 0;
  std::int64_t t_intent = 0, now = 0;
  void take() override { ++takes; }
  void release() override {}
  void home() override {}
  void intent(double l, double a, double p) override {
    ++intents;
    lin = l;
    ang = a;
    pan = p;
    t_intent = now;
  }
  void log(const char* s) override {
    if (std::strstr(s, "turning again") != nullptr) ++turn_agains;
    if (std::strstr(s, "broke away") != nullptr) ++breakaways;
  }
};

// What the filter says about the wheels (its gains and deadband ride in every pose message; the explorer used to steer by them).
struct FilterSays {
  double gain_l, gain_r, deadband;
};
constexpr FilterSays kLearned = {0.0795, 0.0447, 1.77};     // tape-leg5's, the end of a real run (the ratio varied 0.17 to 1.02 between runs)
constexpr FilterSays kPrior = {0.07, 0.07, 1.7};            // before it has learned anything
constexpr FilterSays kWrong = {0.0336, 0.0056, 1.87};       // starts-fwd-rev-01's end: one gain at a sixth of the other
constexpr FilterSays kLearned6 = {0.0915, 0.0768, 1.72};    // tape-leg6's
constexpr FilterSays kLearned7 = {0.0391, 0.0397, 1.77};    // tape-leg7's: the ratio of the two gains was 1.02

struct Sample {
  double x, y, th, v, om;
};

struct Sim {
  Sink sink;
  RigidPlant plant;
  ExploreConfig cfg;
  std::unique_ptr<Explorer> ex;
  TileGrid grid{0.05f, 64};
  FilterSays says = kLearned;
  double pose_lag_s = 0.08;
  double noise_deg = 0, noise_dps = 0;  // the pose's heading and turn rate are this much off (rms), a fixed sequence
  std::uint64_t rng = 0x9E3779B97F4A7C15ULL;
  double gauss() {  // the sum of 12 uniforms less 6: close enough to a normal, and the same on every machine
    double a = -6.0;
    for (int i = 0; i < 12; ++i) {
      rng = rng * 6364136223846793005ULL + 1442695040888963407ULL;
      a += static_cast<double>(rng >> 40) / 16777216.0;
    }
    return a;
  }
  std::int64_t ms = 0;
  std::vector<Sample> hist;
  double next_pose_ms = 0;
  bool granted = false;
  std::string holder;
  int fw_l = 0, fw_r = 0;
  std::int64_t fw_apply_ms = -1, fw_last_ms = -1000000;
  int cmd_l = 0, cmd_r = 0;
  double room_x1 = 7.0, room_y1 = 5.0;
  // what the tests of the back-off set (the other runs leave them as they are):
  double range_cm = 390;         // the sonar's reading (390: nothing in range, as the other runs have it)
  bool stuck_flag = false;       // the filter says STUCK
  bool gyro_down = false;        // the pose frames say the gyro is away
  bool plain_backoff = false;    // the old plain reverse: the angular command zeroed where roverd mixes it

  explicit Sim(const WheelSet& w) : plant(w) {
    noise_deg = g_noise_deg;
    noise_dps = g_noise_dps;
    cfg.box_x0 = -0.2;
    cfg.box_y0 = -0.2;
    cfg.box_x1 = room_x1 + 0.2;
    cfg.box_y1 = room_y1 + 0.2;
    cfg.settle_s = 0.2;
    cfg.max_run_s = 200;
    plant.x = 0.6;
    plant.y = 2.0;
  }
  void start() { ex.reset(new Explorer(cfg, &sink)); }

  void reveal(double reach) {
    const double cell = 0.05;
    const int x0 = static_cast<int>(std::floor((plant.x - reach) / cell)), x1 = static_cast<int>(std::floor((plant.x + reach) / cell));
    const int y0 = static_cast<int>(std::floor((plant.y - reach) / cell)), y1 = static_cast<int>(std::floor((plant.y + reach) / cell));
    for (int cy = y0; cy <= y1; ++cy) {
      for (int cx = x0; cx <= x1; ++cx) {
        const double px = (cx + 0.5) * cell, py = (cy + 0.5) * cell;
        if (std::hypot(px - plant.x, py - plant.y) > reach) continue;
        const bool inside = px > 0.025 && px < room_x1 - 0.025 && py > 0.025 && py < room_y1 - 0.025;
        const bool wall = !inside && px > -0.1 && px < room_x1 + 0.1 && py > -0.1 && py < room_y1 + 0.1;
        const int want = inside ? -30 : (wall ? 30 : 0);
        if (want == 0) continue;
        const int have = grid.get(cx, cy);
        if (have != want) grid.add(cx, cy, want - have);
      }
    }
  }

  void send_cs() {
    ew::ControlStateIn cs;
    std::snprintf(cs.holder_id, sizeof cs.holder_id, "%s", holder.c_str());
    cs.holder_role = holder.empty() ? 0 : 2;
    ex->on_control_state(ms * 1000000, cs);
  }

  Sample at_lag() const {
    const std::int64_t k = std::max<std::int64_t>(0, static_cast<std::int64_t>(hist.size()) - 1 - static_cast<std::int64_t>(std::lround(pose_lag_s * 1000.0)));
    return hist[static_cast<std::size_t>(k)];
  }

  // One millisecond: the explorer (every 5th), the firmware's command, the plant.
  void step() {
    const std::int64_t now = ms * 1000000;
    sink.now = now;
    if (ms % 5 == 0) {
      if (!hist.empty() && static_cast<double>(ms) >= next_pose_ms) {
        next_pose_ms += 1000.0 / 15.0;
        const Sample s = at_lag();
        ExplorePose p;
        p.t_ns = now;
        p.valid = true;
        p.x = s.x;
        p.y = s.y;
        p.heading = wrap(s.th + noise_deg / kDeg * gauss());
        p.v = s.v;
        p.w = s.om + noise_dps / kDeg * gauss();
        p.gain_l = says.gain_l;
        p.gain_r = says.gain_r;
        p.deadband = says.deadband;
        p.flags = stuck_flag ? static_cast<std::uint32_t>(kFlagStuck) : 0;
        p.gyro_valid = !gyro_down;
        ex->on_pose(now, p);
      }
      if (ms % 100 == 0) {
        BusState b;
        b.have_pan = true;
        b.pan_applied_deg = 0;
        b.have_range = true;
        b.range_cm = static_cast<float>(range_cm);
        b.pack_v = 12.1f;
        ew::StateStatusIn st;
        std::snprintf(st.mode, sizeof st.mode, "IDLE");
        st.pack_v = 12.1f;
        ex->on_state(now, b, st);
        reveal(1.2);
      }
      if (ms % 500 == 0) send_cs();
      const int takes = sink.takes;
      ex->tick(now, grid);
      if (sink.takes > takes && !granted && holder.empty()) {
        holder = cfg.controller_id;
        granted = true;
        send_cs();
      }
      if (sink.t_intent == now && sink.intents > 0) {  // roverd mixes it and the serial line carries it: 15 ms
        // plain_backoff: the back-off of before this change, the plain reverse with no steering at all (the angular command
        // zeroed here, where roverd mixes it; the rest of the run is the explorer's own)
        const double ang = (plain_backoff && ex->phase() == Explorer::Phase::kBackoff) ? 0.0 : sink.ang;
        mix(sink.lin, ang, &cmd_l, &cmd_r);
        fw_apply_ms = ms + 15;
        fw_last_ms = fw_apply_ms;
        pending_l = cmd_l;
        pending_r = cmd_r;
      }
    }
    if (fw_apply_ms >= 0 && ms >= fw_apply_ms) {
      fw_l = pending_l;
      fw_r = pending_r;
      fw_apply_ms = -1;
    }
    if (ms - fw_last_ms >= 300) fw_l = fw_r = 0;  // the firmware's command timeout
    plant.step_ms(fw_l, fw_r);
    hist.push_back({plant.x, plant.y, plant.th, plant.v, plant.om});
    ++ms;
  }
  int pending_l = 0, pending_r = 0;
};

// ---- one straight leg ----

struct LegResult {
  bool done = false;
  double seconds = 0;
  double swing_deg = 0;       // the largest heading error from the leg's heading after the first second of the drive
  double swing_first = 0, swing_second = 0;  // ... in the first half and in the second half of the drive
  double rms_deg = 0, end_deg = 0, mean_deg = 0;
  double cross_max_m = 0, cross_end_m = 0;
  double along_m = 0;
  int zero_crossings = 0;     // of the heading error, past +-1.5 degrees
  int turn_agains = 0;
  double max_rate_dps = 0;
  double start_turn_deg = 0;  // the heading change in the first second after the drive began (a start from rest)
  double start_max_deg = 0;   // the largest heading error in the first 2 s
  double start_m_1s = 0;      // how far it had gone in the first second of the drive
  double start_level = 0;     // the highest level (|linear|) asked in the first second
};

LegResult run_leg(const WheelSet& w, const FilterSays& says, double length, double plant_th0_deg, double leg_deg, double lag_s = 0.08) {
  Sim s(w);
  s.says = says;
  s.pose_lag_s = lag_s;
  s.plant.th = plant_th0_deg / kDeg;
  s.cfg.first_leg_m = length;
  s.cfg.first_leg_heading_rad = leg_deg / kDeg;
  s.cfg.leg_max_m = 1.0;
  s.hist.push_back({s.plant.x, s.plant.y, s.plant.th, 0, 0});
  s.start();
  LegResult r;
  const double hdg = leg_deg / kDeg;
  double sx = 0, sy = 0;
  bool driving = false;
  std::int64_t t_drive = 0;
  double sum2 = 0, sum1 = 0;
  long n = 0;
  double prev_e = 0;
  int sign = 0;
  double th_start = 0;
  std::vector<double> errs, times;
  while (!s.ex->ended() && s.ms < 150000 && !r.done) {
    s.step();
    if (s.ms % 5 != 0) continue;
    const bool drv = s.ex->phase() == Explorer::Phase::kDrive;
    if (drv && !driving) {
      driving = true;
      t_drive = s.ms;
      sx = s.plant.x;
      sy = s.plant.y;
      th_start = s.plant.th;
    }
    if (driving && drv) {
      const double e = wrap(s.plant.th - hdg), t = static_cast<double>(s.ms - t_drive) / 1000.0;
      const double ux = std::cos(hdg), uy = std::sin(hdg);
      const double px = s.plant.x - sx, py = s.plant.y - sy;
      r.cross_max_m = std::max(r.cross_max_m, std::fabs(ux * py - uy * px));
      r.max_rate_dps = std::max(r.max_rate_dps, std::fabs(s.plant.om) * kDeg);
      if (t < 1.0) {
        r.start_turn_deg = wrap(s.plant.th - th_start) * kDeg;
        r.start_m_1s = px * ux + py * uy;
        r.start_level = std::max(r.start_level, std::fabs(s.sink.lin));
      }
      if (t < 2.0) r.start_max_deg = std::max(r.start_max_deg, std::fabs(e) * kDeg);
      errs.push_back(e * kDeg);
      times.push_back(t);
      const int sg = e * kDeg > 1.5 ? 1 : (e * kDeg < -1.5 ? -1 : 0);
      if (sg != 0) {
        if (sign != 0 && sg != sign) ++r.zero_crossings;
        sign = sg;
      }
      prev_e = e;
    }
    if (s.ex->stats().legs_done >= 1) {
      r.done = true;
      r.seconds = static_cast<double>(s.ms - t_drive) / 1000.0;
      r.cross_end_m = std::fabs(std::cos(hdg) * (s.plant.y - sy) - std::sin(hdg) * (s.plant.x - sx));
      r.along_m = (s.plant.x - sx) * std::cos(hdg) + (s.plant.y - sy) * std::sin(hdg);
    }
  }
  (void)prev_e;
  if (!errs.empty()) {
    const double tend = times.back();
    double m1 = 0, m2 = 0;
    for (std::size_t i = 0; i < errs.size(); ++i) {
      sum1 += errs[i];
      sum2 += errs[i] * errs[i];
      ++n;
      if (times[i] >= 1.0) {
        r.swing_deg = std::max(r.swing_deg, std::fabs(errs[i]));
        (times[i] < tend / 2 ? m1 : m2) = std::max(times[i] < tend / 2 ? m1 : m2, std::fabs(errs[i]));
      }
    }
    // the first half is taken from the first second: a start that swings is not a growing oscillation
    r.swing_first = m1;
    r.swing_second = m2;
    r.rms_deg = std::sqrt(sum2 / static_cast<double>(n));
    r.mean_deg = sum1 / static_cast<double>(n);
    r.end_deg = errs.back();
  }
  r.turn_agains = s.sink.turn_agains;
  return r;
}

// ---- one pivot ----

struct PivotResult {
  bool done = false;
  double error_deg = 0;      // the heading error when the drive of the leg begins (what the pivot achieved)
  double overshoot_deg = 0;  // the largest excursion past the target, in the direction of the pivot
  int reversals = 0;         // changes of the sign of the drive during the pivot
  int tries = 0;             // pivots begun (1: it went there once)
  double seconds = 0;
  double max_rate_dps = 0;
  double coast_deg = 0;      // the turn after the drive was first cut
};

PivotResult run_pivot(const WheelSet& w, const FilterSays& says, double delta_deg, double lag_s = 0.08) {
  Sim s(w);
  s.says = says;
  s.pose_lag_s = lag_s;
  s.cfg.first_leg_m = 0.4;
  s.cfg.first_leg_heading_rad = delta_deg / kDeg;
  s.hist.push_back({s.plant.x, s.plant.y, s.plant.th, 0, 0});
  s.start();
  PivotResult r;
  const double target = delta_deg / kDeg;
  const double dir = delta_deg >= 0 ? 1.0 : -1.0;
  std::int64_t t0 = 0;
  int last_sign = 0;
  bool was_turn = false, cut = false;
  double th_cut = 0;
  while (!s.ex->ended() && s.ms < 100000 && !r.done) {
    s.step();
    if (s.ms % 5 != 0) continue;
    const auto ph = s.ex->phase();
    if (g_trace && s.ms % 25 == 0 && (ph == Explorer::Phase::kTurn || was_turn))
      std::printf("    t %6.3f phase %d truth %+7.1f deg %+7.1f dps  pose %+7.1f deg  asked ang %+5.2f  fw %4d %4d\n", static_cast<double>(s.ms) / 1000.0, static_cast<int>(ph),
                  s.plant.th * kDeg, s.plant.om * kDeg, s.ex->last_pose().heading * kDeg, s.sink.ang, s.fw_l, s.fw_r);
    if (ph == Explorer::Phase::kTurn) {
      if (!was_turn) {
        was_turn = true;
        t0 = s.ms;
        ++r.tries;
      }
      r.max_rate_dps = std::max(r.max_rate_dps, std::fabs(s.plant.om) * kDeg);
      const int sg = s.sink.ang > 0.001 ? 1 : (s.sink.ang < -0.001 ? -1 : 0);
      if (sg != 0) {
        if (last_sign != 0 && sg != last_sign) ++r.reversals;
        last_sign = sg;
      }
      if (sg == 0 && last_sign != 0 && !cut) {
        cut = true;
        th_cut = s.plant.th;
      }
      r.overshoot_deg = std::max(r.overshoot_deg, dir * wrap(s.plant.th - target) * kDeg);
    } else if (was_turn) {
      if (ph == Explorer::Phase::kDrive) {
        r.done = true;
        r.error_deg = wrap(s.plant.th - target) * kDeg;
        r.seconds = static_cast<double>(s.ms - t0) / 1000.0;
      }
      was_turn = false;
    }
    if (cut && !r.done) r.coast_deg = dir * wrap(s.plant.th - th_cut) * kDeg;
  }
  return r;
}

// ---- one back-off (docs/2026-12-07-unequal-wheels.md "Reversing") ----
//
// A first leg is driven at cruise (the trim learns what the floor needs), and the back-off is triggered: the sonar's reading
// goes under stop_cm (a range stop) or the filter says STUCK. The heading measured is the plant's true one, not the pose's.

struct BackoffOpts {
  bool stuck = false;      // the trigger: the filter's STUCK, instead of a range stop
  bool plain = false;      // the old plain reverse: the angular command zeroed at the mix (the fault this record fixes)
  int trigger_ms = 10000;  // when the trigger is set, from the run's start (the first station's sweep takes about 7 s)
  int gyro_gap_ms = 0;     // the gyro goes away this long, 0.5 s into the back-off (0: never)
};

struct BackoffResult {
  bool saw = false;            // the back-off phase was seen
  bool done = false;           // it ended (the phase left kBackoff)
  double hdg0_deg = 0;         // the true heading when it began
  double end_err_deg = 0;      // the heading it ended with, off the heading it began with (degrees)
  double dist_m = 0;           // how far it backed: the straight-line distance of the back-off
  double wall_s = 0;           // the back-off's wall time
  bool wheels_stopped = true;  // every tick the wheels were held, the command asked for zero motion
  double hold_s = 0;           // the time the wheels were held (the gyro away)
};

BackoffResult run_backoff(const WheelSet& w, const FilterSays& says, const BackoffOpts& o) {
  Sim s(w);
  s.says = says;
  s.plain_backoff = o.plain;
  s.cfg.first_leg_m = 1.0;
  s.cfg.first_leg_heading_rad = 0;
  s.hist.push_back({s.plant.x, s.plant.y, s.plant.th, 0, 0});
  s.start();
  BackoffResult r;
  bool in = false;
  double x0 = 0, y0 = 0, th0 = 0;
  std::int64_t t0 = 0;
  std::int64_t gap_from = -1, gap_until = -1;
  while (!s.ex->ended() && s.ms < 60000 && !r.done) {
    if (!r.saw && s.ms >= o.trigger_ms) {
      if (o.stuck) s.stuck_flag = true;
      else s.range_cm = 30;
    }
    // the real filter drops STUCK once the wheels are driven backward (the rover is moving again); so does this rig
    if (s.stuck_flag && s.ex->phase() == Explorer::Phase::kBackoff) s.stuck_flag = false;
    if (o.gyro_gap_ms > 0 && r.saw && !r.done && gap_from < 0 && s.ms - t0 >= 500) {
      s.gyro_down = true;
      gap_from = s.ms;
      gap_until = s.ms + o.gyro_gap_ms;
    }
    if (gap_until >= 0 && s.ms >= gap_until) {
      s.gyro_down = false;
      gap_until = -1;
    }
    s.step();
    if (s.ms % 5 != 0) continue;
    const bool bo = s.ex->phase() == Explorer::Phase::kBackoff;
    if (bo && !r.saw) {
      r.saw = in = true;
      th0 = s.plant.th;
      x0 = s.plant.x;
      y0 = s.plant.y;
      t0 = s.ms;
    }
    if (in) {
      if (s.ex->gyro_holding()) {
        if (s.ex->cmd_linear() != 0.0) r.wheels_stopped = false;
        r.hold_s += 0.005;
      }
      if (!bo) {
        r.done = true;
        r.hdg0_deg = th0 * kDeg;
        r.end_err_deg = std::fabs(wrap(s.plant.th - th0)) * kDeg;
        r.dist_m = std::hypot(s.plant.x - x0, s.plant.y - y0);
        r.wall_s = static_cast<double>(s.ms - t0) / 1000.0;
      }
    }
  }
  return r;
}

void print_leg(const char* tag, const LegResult& r) {
  std::printf("  %-34s done %d %5.1f s  swing %5.1f deg (1st half %4.1f, 2nd %4.1f)  rms %4.1f  mean %+5.1f  end %+5.1f  cross max %.3f m end %.3f m  crossings %d  turn-agains %d  peak rate %5.1f dps\n",
              tag, r.done, r.seconds, r.swing_deg, r.swing_first, r.swing_second, r.rms_deg, r.mean_deg, r.end_deg, r.cross_max_m, r.cross_end_m,
              r.zero_crossings, r.turn_agains, r.max_rate_dps);
}
void print_start(const char* tag, const LegResult& r) {
  std::printf("  %-34s first second: turned %+5.1f deg, went %.3f m, level %.2f; worst error in 2 s %4.1f deg\n", tag, r.start_turn_deg, r.start_m_1s,
              r.start_level, r.start_max_deg);
}
void print_pivot(const char* tag, double delta, const PivotResult& r) {
  std::printf("  %-34s %+5.0f deg: done %d error %+5.1f overshoot %4.1f reversals %d tries %d %4.1f s peak %5.1f dps coast %4.1f\n", tag, delta, r.done,
              r.error_deg, r.overshoot_deg, r.reversals, r.tries, r.seconds, r.max_rate_dps, r.coast_deg);
}
void print_backoff(const char* tag, const BackoffResult& r) {
  std::printf("  %-34s saw %d done %d  ended %4.1f deg off  backed %.3f m in %4.2f s  wheels held %d (%.2f s)\n", tag, r.saw, r.done, r.end_err_deg,
              r.dist_m, r.wall_s, r.wheels_stopped, r.hold_s);
}

}  // namespace

int main(int argc, char** argv) {
  for (int i = 1; i < argc; ++i)
    if (std::strcmp(argv[i], "--table") == 0) table_only = true;
    else if (std::strcmp(argv[i], "--trace") == 0) g_trace = true;

  struct Know {
    const char* name;
    FilterSays says;
  };
  const Know knows[] = {{"learned gains (leg5's)", kLearned}, {"learned gains (leg6's)", kLearned6}, {"learned gains (leg7's)", kLearned7},
                        {"prior gains", kPrior}, {"a wrong learned pair", kWrong}};

  std::printf("a 3 m leg on the real carpet's wheels (right wheel 14 %% weak), heading 0 at the start, pose 15 Hz and 0.08 s old\n");
  for (const Know& k : knows) {
    const LegResult r = run_leg(kCarpet20261207, k.says, 3.0, 0, 0);
    print_leg(k.name, r);
    check(r.done, "a 3 m leg is driven to its end on the carpet's wheels");
    check(r.swing_deg <= 8.0, "the 3 m leg's heading stays within 8 degrees after its first second", r.swing_deg, 8.0);
    check(r.swing_second <= r.swing_first + 2.0, "the swing does not grow from the first half to the second", r.swing_second, r.swing_first);
    check(r.zero_crossings <= 4, "the heading does not hunt (at most 4 crossings of +-1.5 degrees in 3 m)", r.zero_crossings, 4);
    check(r.turn_agains == 0, "no leg is turned again", r.turn_agains, 0);
    check(r.cross_end_m <= 0.25, "the leg ends within 0.25 m of its line", r.cross_end_m, 0.25);
  }
  std::printf("the same on other floors and with a worse pose: a 0.25 s old pose (the laptop's 15 Hz bus lag), the heading 0.5 degrees and the turn rate\n"
              "  2 degrees/s off at every frame, a right wheel 25 %% weak, the left wheel the weak one, a deep pile (twice the drag, half again the friction)\n");
  {
    struct Stress {
      const char* name;
      const WheelSet* w;
      double lag, noise_deg, noise_dps;
      double swing_max;  // the band: the first-half swing of a floor whose weak wheel is the other one is the start's, while the trim turns round
    };
    const Stress stress[] = {{"0.25 s old pose", &kCarpet20261207, 0.25, 0, 0, 12.0},
                             {"noisy pose", &kCarpet20261207, 0.08, 0.5, 2.0, 12.0},
                             {"noisy pose, 0.25 s old", &kCarpet20261207, 0.25, 0.5, 2.0, 12.0},
                             {"right wheel 25 % weak", &kWeakRight25, 0.08, 0, 0, 12.0},
                             {"left wheel weak (the prior's wrong sign)", &kWeakLeft, 0.08, 0, 0, 16.0},
                             {"deep pile", &kDeepPile, 0.08, 0, 0, 12.0},
                             {"deep pile, noisy, 0.25 s", &kDeepPile, 0.25, 0.5, 2.0, 12.0}};
    for (const Stress& st : stress) {
      g_noise_deg = st.noise_deg;
      g_noise_dps = st.noise_dps;
      const LegResult r = run_leg(*st.w, kLearned, 3.0, 0, 0, st.lag);
      print_leg(st.name, r);
      check(r.done, "a 3 m leg is driven to its end on a worse floor or pose", r.done, 1);
      check(r.swing_deg <= st.swing_max, "its heading stays within its band", r.swing_deg, st.swing_max);
      check(r.swing_second <= r.swing_first + 3.0, "... and the swing does not grow", r.swing_second, r.swing_first);
      check(r.zero_crossings <= 6, "... and does not hunt", r.zero_crossings, 6);
      check(r.turn_agains == 0, "... and the leg is not turned again", r.turn_agains, 0);
      g_noise_deg = g_noise_dps = 0;
    }
  }
  std::printf("a start from rest (the first second of a leg, level and heading from the explorer's own start)\n");
  for (const Know& k : knows) {
    const LegResult r = run_leg(kCarpet20261207, k.says, 1.0, 0, 0);
    print_start(k.name, r);
    check(std::fabs(r.start_turn_deg) <= 10.0, "a start from rest does not turn the rover by more than 10 degrees in its first second", r.start_turn_deg, 10.0);
    check(r.start_m_1s >= 0.03, "and it is under way after a second", r.start_m_1s, 0.03);
  }
  std::printf("pivots on the carpet's wheels (error when the leg begins, overshoot, reversals of the drive)\n");
  const double deltas[] = {30, -30, 90, -90, 135, -135};
  for (const double d : deltas) {
    const PivotResult r = run_pivot(kCarpet20261207, kLearned, d);
    print_pivot("learned gains", d, r);
    check(r.done, "a pivot is completed", d, 0);
    check(std::fabs(r.error_deg) <= 7.0, "a pivot ends within 7 degrees of its heading", r.error_deg, 7.0);
    check(r.overshoot_deg <= 12.0, "a pivot does not overshoot its heading by more than 12 degrees", r.overshoot_deg, 12.0);
    check(r.reversals <= 2, "a pivot reverses its drive at most twice (no hunting)", r.reversals, 2);
    check(r.tries <= 3, "a pivot is begun at most three times", r.tries, 3);
  }
  std::printf("pivots with a worse pose (0.25 s old, noisy) and on the other floors\n");
  {
    struct PStress {
      const char* name;
      const WheelSet* w;
      double lag, noise_deg, noise_dps, delta;
    };
    const PStress ps[] = {{"0.15 s old pose", &kCarpet20261207, 0.15, 0, 0, 90},       {"0.15 s old pose", &kCarpet20261207, 0.15, 0, 0, -90},
                          {"noisy pose", &kCarpet20261207, 0.08, 0.5, 2.0, 90},         {"noisy pose", &kCarpet20261207, 0.08, 0.5, 2.0, -45},
                          {"right wheel 25 % weak", &kWeakRight25, 0.08, 0, 0, 90},     {"right wheel 25 % weak", &kWeakRight25, 0.08, 0, 0, -90},
                          {"left wheel weak", &kWeakLeft, 0.08, 0, 0, 90},               {"deep pile", &kDeepPile, 0.08, 0, 0, 90},
                          {"deep pile", &kDeepPile, 0.08, 0, 0, -135}};
    for (const PStress& p : ps) {
      g_noise_deg = p.noise_deg;
      g_noise_dps = p.noise_dps;
      const PivotResult r = run_pivot(*p.w, kLearned, p.delta, p.lag);
      print_pivot(p.name, p.delta, r);
      check(r.done, "a pivot is completed on a worse floor or pose", p.delta, 0);
      check(std::fabs(r.error_deg) <= 9.0, "... within 9 degrees of its heading", r.error_deg, 9.0);
      check(r.overshoot_deg <= 15.0, "... without overshooting by more than 15 degrees", r.overshoot_deg, 15.0);
      check(r.reversals <= 2, "... reversing the drive at most twice", r.reversals, 2);
      g_noise_deg = g_noise_dps = 0;
    }
    // A known limit, printed and not held to: with a pose 0.25 s old a pivot turns 15 to 25 degrees before the pose can say so, and a
    // correction of what it overshot does the same again (before this change it hunted worse: the dated record has both).
    const PivotResult slow = run_pivot(kCarpet20261207, kLearned, 90, 0.25);
    print_pivot("0.25 s old pose (not held to)", 90, slow);
  }
  std::printf("a run of explored legs and pivots (no pass or fail on the path, only on what went wrong): the cut learns the coast (the second pivot of a run ends nearer its heading than the first need not, never further)\n");
  {
    Sim s(kCarpet20261207);
    s.says = kLearned;
    s.cfg.box_x1 = 3.2;
    s.cfg.box_y1 = 3.2;
    s.room_x1 = 3.0;
    s.room_y1 = 3.0;
    s.plant.x = 0.5;
    s.plant.y = 1.5;
    s.cfg.max_run_s = 150;
    s.cfg.max_path_m = 60;
    s.hist.push_back({s.plant.x, s.plant.y, s.plant.th, 0, 0});
    s.start();
    while (!s.ex->ended() && s.ms < 150000) s.step();
    const ExploreStats& st = s.ex->stats();
    std::printf("  a room of 3 x 3 m, 150 s: %s; legs %llu done %llu, turned again %d, pivot stalls %llu, stucks %llu, path %.1f m\n", s.ex->reason(),
                static_cast<unsigned long long>(st.legs), static_cast<unsigned long long>(st.legs_done), s.sink.turn_agains,
                static_cast<unsigned long long>(st.pivot_stalls), static_cast<unsigned long long>(st.stucks), st.path_m);
    check(st.legs_done >= 5, "the explorer drives legs in a room on the carpet's wheels", static_cast<double>(st.legs_done), 5);
    check(s.sink.turn_agains <= 1, "and rarely turns a leg again", s.sink.turn_agains, 1);
    check(st.pivot_stalls == 0 && st.stucks == 0, "and nothing is stuck or stalled", static_cast<double>(st.stucks), 0);
  }
  std::printf("the matched wheels: nothing may get worse\n");
  {
    const LegResult r = run_leg(kEqual, kPrior, 3.0, 0, 0);
    print_leg("equal wheels, prior gains", r);
    // (the explorer's first trim is the carpet's, 0.08: on matched wheels the first leg swings 6 degrees to the left before the trim is
    // learned away; the explorer used to hold them exactly. The second leg of a run starts with the learned trim.)
    check(r.done && r.swing_deg <= 8.0 && r.turn_agains == 0, "the matched wheels hold a 3 m leg within 8 degrees", r.swing_deg, 8.0);
    check(r.swing_second <= 4.0, "... and have learned the trim away by the leg's second half", r.swing_second, 4.0);
    const PivotResult p = run_pivot(kEqual, kPrior, 90);
    print_pivot("equal wheels", 90, p);
    check(p.done && std::fabs(p.error_deg) <= 7.0 && p.overshoot_deg <= 12.0, "and a 90 degree pivot", p.error_deg, 7.0);
  }
  std::printf("the back-off holds its heading (docs/2026-12-07-unequal-wheels.md \"Reversing\")\n");
  {
    BackoffOpts o;  // the carpet: a back-off after a range stop and one after a STUCK, each with the steering on and with
                    // the old plain reverse (the angular zeroed at the mix) -- the fault the record fixes, and the fix
    const BackoffResult on = run_backoff(kCarpet20261207, kLearned, o);
    print_backoff("carpet, range stop, steering on", on);
    o.plain = true;
    const BackoffResult off = run_backoff(kCarpet20261207, kLearned, o);
    print_backoff("carpet, range stop, plain (the old way)", off);
    o.plain = false;
    o.stuck = true;
    const BackoffResult on_s = run_backoff(kCarpet20261207, kLearned, o);
    print_backoff("carpet, STUCK, steering on", on_s);
    o.plain = true;
    const BackoffResult off_s = run_backoff(kCarpet20261207, kLearned, o);
    print_backoff("carpet, STUCK, plain (the old way)", off_s);
    o.plain = false;
    o.stuck = false;
    o.gyro_gap_ms = 300;  // the gyro away 0.3 s in the middle of a back-off
    const BackoffResult gap = run_backoff(kCarpet20261207, kLearned, o);
    print_backoff("carpet, range stop, the gyro away 0.3 s mid-way", gap);
    check(on.saw && on.done, "the back-off after a range stop is seen and completes", on.done, 1);
    check(off.saw && off.done, "... and the same run with the steering off", off.done, 1);
    check(on_s.saw && on_s.done, "the back-off after a STUCK is seen and completes", on_s.done, 1);
    check(off_s.saw && off_s.done, "... and the same run with the steering off", off_s.done, 1);
    check(on.end_err_deg <= 3.0, "the back-off after a range stop ends within 3 degrees of the heading it began with", on.end_err_deg, 3.0);
    check(off.end_err_deg > 6.0, "... and the same run with the steering off ends more than 6 degrees off (the fault it fixes)", off.end_err_deg, 6.0);
    check(on_s.end_err_deg <= 3.0, "the back-off after a STUCK ends within 3 degrees of the heading it began with", on_s.end_err_deg, 3.0);
    check(off_s.end_err_deg > 6.0, "... and the same run with the steering off ends more than 6 degrees off", off_s.end_err_deg, 6.0);
    check(std::fabs(on.dist_m - off.dist_m) <= 0.2 * off.dist_m, "the distance backed is within 20 percent of the old one (range stop)", on.dist_m,
          off.dist_m);
    check(std::fabs(on_s.dist_m - off_s.dist_m) <= 0.2 * off_s.dist_m, "the distance backed is within 20 percent of the old one (STUCK)", on_s.dist_m,
          off_s.dist_m);
    BackoffOpts e;  // the matched wheels: the trim must not swing a healthy rover
    const BackoffResult em = run_backoff(kEqual, kPrior, e);
    print_backoff("matched wheels, range stop", em);
    check(em.saw && em.done && em.end_err_deg <= 3.0, "on matched wheels the back-off ends within 3 degrees", em.end_err_deg, 3.0);
    check(gap.saw && gap.done, "the gyro away mid-back-off: the back-off completes", gap.done, 1);
    check(gap.wheels_stopped, "... and the wheels are commanded to zero through the hold", 1, 0);
    check(gap.hold_s >= 0.3, "... and they are held for the 0.3 s the gyro is away (and the resume)", gap.hold_s, 0.3);
    // The back-off's time budget counts only the time the wheels are driven: the wall time is the budget plus the hold.
    check(gap.wall_s >= 1.2 + 0.3 && gap.wall_s - gap.hold_s <= 1.2 + 0.05, "... and its time counts only the driven time (wall >= budget + hold)",
          gap.wall_s - gap.hold_s, 1.2);
  }
  if (table_only) return 0;
  if (failures == 0) std::printf("test_explorer_lopsided: ok\n");
  return failures == 0 ? 0 : 1;
}
