// Host test of the station rule (pi/slam/station.hpp) on made-up drives: a stop with a +-70 degree sweep is one
// station; a small head scan, a sweep while driving, a stop that never sweeps and a sweep too short are none; a
// second sweep at the same place is a repeat, a leg or a turn in place makes a new station; a body that moves
// during the sweep ends it; LOST ends a candidate; the sweep and the pose come out as they went in; the rule
// is a function of the events alone (twice gives the same).
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "station.hpp"

namespace {

using rover::slam::PoseIn;
using rover::slam::Station;
using rover::slam::StationConfig;
using rover::slam::StationDetector;

int failures = 0;

void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}

constexpr std::int64_t kS = 1000000000;

// A scripted drive: the body at (x, y, h) for a time with the head doing something, then the next piece.
struct Drive {
  StationDetector det;
  std::int64_t t = 1 * kS;
  double x = 0, y = 0, h = 0;
  std::vector<Station> got;
  std::int64_t next_pose = 0, next_state = 0;
  double pan = 0;
  bool driving = false;
  bool lost = false;
  bool have_range = true;  // the State carries a sonar reading

  explicit Drive(const StationConfig& c = StationConfig()) : det(c) { next_pose = next_state = t; }

  void collect() {
    if (const Station* s = det.pending()) {
      got.push_back(*s);
      det.clear_pending();
    }
  }
  // Advances time by seconds with the head at pan(t - t0), the body still or moving at (vx, w).
  template <class PanFn>
  void run(double seconds, PanFn&& pan_fn, double vx = 0, double w = 0) {
    const std::int64_t t0 = t, end = t + static_cast<std::int64_t>(seconds * 1e9);
    while (next_pose < end || next_state < end) {
      if (next_pose <= next_state) {
        const std::int64_t at = next_pose;
        const double dt = 1.0 / 15;
        x += vx * std::cos(h) * dt;
        y += vx * std::sin(h) * dt;
        h += w * dt;
        PoseIn p;
        p.t_ns = at;
        p.valid = true;
        p.x = x;
        p.y = y;
        p.heading = h;
        p.v = vx;
        p.w = w;
        p.driven = driving;
        p.flags = lost ? static_cast<std::uint32_t>(rover::slam::kFlagLost) : 0u;
        p.var_x = p.cov[0] = 0.0004;
        p.var_y = p.cov[4] = 0.0009;
        p.var_h = p.cov[8] = 0.001;
        det.on_pose(p);
        next_pose += static_cast<std::int64_t>(kS / 15);
      } else {
        const std::int64_t at = next_state;
        pan = pan_fn(static_cast<double>(at - t0) * 1e-9);
        det.on_state(at, true, pan, have_range, 150.0 + 10.0 * std::sin(pan * 0.05));
        next_state += kS / 20;
      }
      collect();
    }
    t = end;
  }
  void still(double seconds) {
    run(seconds, [&](double) { return pan; });
  }
  // The wander's scan: from 0 to -70 to +70 and back to 0 at 62.5 deg/s, then rests.
  void sweep70() {
    run(9.0, [](double s) {
      const double r = 62.5;
      if (s < 1.0) return 0.0;
      const double u = s - 1.0;
      if (u < 70 / r) return -r * u;
      if (u < 210 / r) return -70 + r * (u - 70 / r);
      if (u < 280 / r) return 70 - r * (u - 210 / r);
      return 0.0;
    });
  }
  void small_scan() {
    run(6.0, [](double s) { return 20.0 * std::sin(s * 2.0); });
    pan = 0;
  }
  void finish() {
    det.finish(t);
    collect();
  }
};

void one_sweep_is_one_station() {
  Drive d;
  d.still(2.0);
  d.sweep70();
  d.still(3.0);
  d.finish();
  check(d.got.size() == 1, "a stop with a +-70 sweep is one station", static_cast<double>(d.got.size()), 1);
  if (d.got.empty()) return;
  const Station& s = d.got[0];
  check(s.id == 0, "the first id is 0", s.id, 0);
  check(std::fabs(static_cast<double>(s.pan_min_deg) + 70) < 1.5 && std::fabs(static_cast<double>(s.pan_max_deg) - 70) < 1.5, "the sweep's extremes", static_cast<double>(s.pan_max_deg), 70);
  check(s.n_sweep > 150 && s.n_sweep < 260, "the sweep is the State samples since the stop", s.n_sweep, 200);
  check(s.sweep[0].t_ns >= s.t_stop_ns, "the sweep starts at the stop");
  check(std::fabs(static_cast<double>(s.t_stop_ns) * 1e-9 - 1.0) < 0.1, "the stop is where the rest began", static_cast<double>(s.t_stop_ns) * 1e-9, 1.0);
  check(s.t_end_ns > s.t_stop_ns + 5 * kS, "complete after the sweep", static_cast<double>(s.t_end_ns - s.t_stop_ns) * 1e-9, 9);
  check(std::fabs(s.cov[0] - 0.0004) < 1e-12 && std::fabs(s.cov[4] - 0.0009) < 1e-12 && std::fabs(s.cov[8] - 0.001) < 1e-12, "the covariance comes with it");
  double pan = 0;
  check(s.pan_at(s.sweep[40].t_ns, &pan) && std::fabs(pan - static_cast<double>(s.sweep[40].pan_deg)) < 1e-4, "pan_at at a sample");
  const std::int64_t mid = (s.sweep[40].t_ns + s.sweep[41].t_ns) / 2;
  check(s.pan_at(mid, &pan) && std::fabs(pan - 0.5 * static_cast<double>(s.sweep[40].pan_deg + s.sweep[41].pan_deg)) < 1e-3, "pan_at between two");
  check(!s.pan_at(s.sweep[s.n_sweep - 1].t_ns + kS, &pan), "pan_at after the sweep says no");
  check(d.det.stats().rests == 1 && d.det.stats().stations == 1, "one stop, one station");
}

void not_stations() {
  {  // a small scan
    Drive d;
    d.still(1.0);
    d.small_scan();
    d.still(2.0);
    d.finish();
    check(d.got.empty(), "a +-20 degree scan is no station");
    check(d.det.stats().rests_no_sweep == 1, "and it is counted as a stop without a wide sweep", static_cast<double>(d.det.stats().rests_no_sweep), 1);
  }
  {  // never sweeps
    Drive d;
    d.still(10.0);
    d.finish();
    check(d.got.empty(), "a stop with no sweep is no station");
  }
  {  // a sweep of 90 degrees (too short)
    Drive d;
    d.still(1.0);
    d.run(6.0, [](double s) { return s < 1 ? 0.0 : (s < 2.5 ? -45.0 * (s - 1.0) / 1.5 : (s < 4 ? -45.0 + 90.0 * (s - 2.5) / 1.5 : 45.0)); });
    d.still(3.0);
    d.finish();
    check(d.got.empty(), "a 90 degree sweep is no station");
  }
  {  // sweeping while driving
    Drive d;
    d.driving = true;
    d.run(9.0, [](double s) { return s < 4.5 ? -140.0 * s / 9 + 0 : 70.0 - 140.0 * (s - 4.5) / 9; }, 0.1, 0.0);
    d.finish();
    check(d.got.empty(), "a sweep while driving is no station");
  }
}

void repeat_and_new_places() {
  Drive d;
  d.still(1.0);
  d.sweep70();
  d.still(1.0);
  d.sweep70();  // the same place again
  d.still(1.0);
  check(d.got.size() == 1, "a second sweep at the same stop is not a second station", static_cast<double>(d.got.size()), 1);
  // a nudge of 12 cm (past the still radius, so a new stop) and a degree, then another sweep: the same place
  d.x += 0.12;
  d.h += 0.02;
  d.still(1.0);
  d.sweep70();
  d.still(1.0);
  check(d.got.size() == 1, "a nudge of 12 cm does not make a new place", static_cast<double>(d.got.size()), 1);
  check(d.det.stats().repeats >= 1, "the repeats are counted", static_cast<double>(d.det.stats().repeats), 1);
  // a leg of 0.5 m: a new station
  d.driving = true;
  d.run(3.0, [&](double) { return 0.0; }, 0.17, 0.0);
  d.driving = false;
  d.still(1.0);
  d.sweep70();
  d.still(2.0);
  check(d.got.size() == 2, "a leg and a sweep make a new station", static_cast<double>(d.got.size()), 2);
  if (d.got.size() == 2) {
    check(d.got[1].id == 1 && d.got[1].x > 0.4, "its id and place", d.got[1].x, 0.5);
    check(d.got[1].t_stop_ns > d.got[0].t_end_ns, "stations are in time order");
  }
  // a turn in place of 90 degrees: a new station too
  d.driving = true;
  d.run(2.0, [&](double) { return 0.0; }, 0.0, 0.8);
  d.driving = false;
  d.still(1.0);
  d.sweep70();
  d.still(2.0);
  check(d.got.size() == 3, "a turn of 90 degrees in place and a sweep make a new station", static_cast<double>(d.got.size()), 3);
}

void motion_ends_the_sweep() {
  // The body starts to move once the head has swept: the station is complete at that moment.
  Drive d;
  d.still(1.0);
  d.run(5.0, [](double s) { return s < 1 ? 0.0 : 70.0 * std::sin((s - 1.0) * 3.0); });
  // the head is still swinging through +-70 (never settled); the body now drives off
  d.driving = true;
  d.run(2.0, [&](double) { return d.pan; }, 0.15, 0.0);
  d.finish();
  check(d.got.size() == 1, "a sweep that is cut off by the body moving is a station", static_cast<double>(d.got.size()), 1);
  if (!d.got.empty()) check(d.det.stats().ended_by_motion == 1, "and was ended by the motion", static_cast<double>(d.det.stats().ended_by_motion), 1);
}

void lost_ends_a_candidate() {
  Drive d;
  d.still(1.0);
  d.run(2.5, [](double s) { return s < 1.0 ? 0.0 : -62.5 * (s - 1.0); });  // half a sweep
  d.lost = true;
  d.still(1.0);
  d.lost = false;
  d.still(3.0);
  d.finish();
  check(d.got.empty(), "a candidate ended by LOST with only half a sweep is no station");
  check(d.det.stats().lost >= 1, "LOST is counted");
}

// No range sensor (the real rover): the camera-as-range sweep is +-45 degrees with no sonar reading in State. Before slam_range_sensor = none was
// taken into account no station was ever made (30 readings never came); with it a +-45 sweep is one, and a LOST pose makes one only when allowed.
void no_range_sweeps() {
  auto sweep45 = [](Drive* d) {
    d->run(9.0, [](double s) {
      const double r = 30.0;
      if (s < 1.0) return 0.0;
      const double u = s - 1.0;
      if (u < 45 / r) return -r * u;
      if (u < 135 / r) return -45 + r * (u - 45 / r);
      if (u < 180 / r) return 45 - r * (u - 135 / r);
      return 0.0;
    });
  };
  {
    Drive d;  // the sonar's configuration, no readings: no station (what the real rover got)
    d.have_range = false;
    d.still(2.0);
    sweep45(&d);
    d.still(3.0);
    d.finish();
    check(d.got.empty(), "no readings, the default rule: no station");
  }
  {
    StationConfig c;
    c.no_range = true;
    c.sweep_span_deg = 80.0;
    Drive d(c);
    d.have_range = false;
    d.still(2.0);
    sweep45(&d);
    d.still(3.0);
    d.finish();
    check(d.got.size() == 1, "no range sensor: a +-45 sweep is one station", static_cast<double>(d.got.size()), 1);
  }
  for (int allow = 0; allow < 2; ++allow) {
    StationConfig c;
    c.no_range = true;
    c.sweep_span_deg = 80.0;
    c.lost_ok = allow != 0;
    Drive d(c);
    d.have_range = false;
    d.lost = true;
    d.still(2.0);
    sweep45(&d);
    d.still(3.0);
    d.finish();
    check(d.got.size() == (allow != 0 ? 1u : 0u), allow != 0 ? "a LOST pose makes a station when allowed" : "a LOST pose makes none by default", static_cast<double>(d.got.size()), allow);
  }
}

void deterministic() {
  const auto run_once = [] {
    Drive d;
    d.still(1.5);
    d.sweep70();
    d.still(1.0);
    d.driving = true;
    d.run(3.0, [&](double) { return 0.0; }, 0.17, 0.05);
    d.driving = false;
    d.still(1.0);
    d.sweep70();
    d.still(2.0);
    d.finish();
    return d.got;
  };
  const std::vector<Station> a = run_once(), b = run_once();
  bool same = a.size() == b.size() && a.size() == 2;
  for (std::size_t i = 0; same && i < a.size(); ++i) {
    same = a[i].id == b[i].id && a[i].x == b[i].x && a[i].y == b[i].y && a[i].n_sweep == b[i].n_sweep && a[i].t_stop_ns == b[i].t_stop_ns &&
           a[i].t_end_ns == b[i].t_end_ns;
  }
  check(same, "the same events give the same stations");
}

void continuing_a_map() {
  // A map that goes on: the last station was here, so a sweep at this place is a repeat, and ids go on.
  StationDetector det(StationConfig(), 7);
  det.set_last_station(0.02, 0.0, 0.0);
  Drive d;
  d.det.set_last_station(0.02, 0.0, 0.0);
  d.still(1.0);
  d.sweep70();
  d.still(2.0);
  d.finish();
  check(d.got.empty() && d.det.stats().repeats == 1, "a sweep at the last station's place is a repeat");
  check(det.next_id() == 7, "ids start where they are told", det.next_id(), 7);
}

}  // namespace

int main() {
  one_sweep_is_one_station();
  not_stations();
  repeat_and_new_places();
  motion_ends_the_sweep();
  lost_ends_a_candidate();
  no_range_sweeps();
  deterministic();
  continuing_a_map();
  if (failures != 0) {
    std::fprintf(stderr, "test_station: %d failed\n", failures);
    return 1;
  }
  std::puts("test_station: ok");
  return 0;
}
