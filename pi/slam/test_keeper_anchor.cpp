// Host test of the keeper's handoff of the home marker's sighting to the corrector (station_keeper.hpp on_home_anchor and on_station, rover-bot#45;
// docs/2026-12-10-landmark-matching-real.md): what test_map_anchor leaves out. The map worker offers the sighting to the keeper (on_home_anchor);
// the keeper holds it for the next station it makes and gives it to the corrector there as an anchor of the pose graph (a Prior on that node).
//
//   applying          on_home_anchor says TRUE (the graph moves the frame); the next station carries the sighting's transform as a prior, once
//   newest wins       two sightings before a station: the newer one is the anchor
//   stale             a sighting older than 90 s when the station comes is counted stale and not used
//   shadow            on_home_anchor says FALSE (the worker shifts the frame itself); the shadow graph gets that whole shift of the odometry
//                     frame (on_odom) as its anchor, and nothing when the worker has no shift on
//   no corrector      on_home_anchor says FALSE and nothing is held
//
// No pictures, no OpenCV: the stations come with no keyframes and the corrector's matcher refuses every pair, so the anchor is the only thing that
// reaches the graph.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "live_correction.hpp"
#include "station_keeper.hpp"

namespace {

using namespace rover::slam;

int failures = 0;

void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}

constexpr std::int64_t kS = 1000000000LL;

struct Rig {
  SpscRing<KeyFrameSlot> frames{8};
  SpscRing<KeepMsg> out{256};
  Mapper mapper{MapConfig()};
  std::unique_ptr<Keeper> keeper;
  LiveCorrector* live = nullptr;
  std::uint32_t next_id = 0;

  explicit Rig(bool apply, bool with_corrector = true) {
    KeeperConfig kc;  // no root: nothing is saved, every station is kept
    keeper.reset(new Keeper(kc, nullptr, nullptr, &frames, &out));
    if (!with_corrector) return;
    LiveCorrectionConfig lc;
    lc.enabled = true;
    lc.apply = apply;
    lc.redraw = false;
    lc.corr.screen = false;
    std::unique_ptr<LiveCorrector> l(new LiveCorrector(lc, MapConfig()));
    l->set_matcher([](const StationRec&, const StationRec&, bool, double, double, double) {
      PairMatch pm;
      pm.ok = false;
      pm.why = "the test's matcher refuses";
      return pm;
    });
    keeper->set_live(std::move(l));
    live = keeper->live();
    live->extras_begin("");  // the counters from here
  }
  // A station at rest from t_stop_s, at (x, y, h) of the odometry frame.
  void station(double t_stop_s, double x, double y, double h) {
    Station st;
    st.id = next_id++;
    st.t_stop_ns = static_cast<std::int64_t>(t_stop_s * 1e9);
    st.t_end_ns = st.t_stop_ns + 3 * kS;
    st.x = x;
    st.y = y;
    st.heading = h;
    st.cov[0] = st.cov[4] = 0.01;
    st.cov[8] = 0.001;
    PoseIn p;
    p.valid = true;
    p.t_ns = st.t_end_ns;
    p.x = x;
    p.y = y;
    p.heading = h;
    keeper->on_station(st, mapper, p, true);
  }
  bool sight(double t_s, double tx, double ty, double turn) {
    FrameOrigin shift;
    shift.on = true;
    shift.x = tx;
    shift.y = ty;
    shift.heading = turn;
    MapObserver::ShiftDetail d;
    d.sigma_m = 0.07;
    d.sigma_turn = 0.04;
    d.heading = true;
    return keeper->on_home_anchor(shift, d, static_cast<std::int64_t>(t_s * 1e9));
  }
  // corr_anchors_used, corr_anchors_stale: the run's counters
  std::pair<int, int> anchors() {
    int used = -1, stale = -1;
    for (const auto& kv : live->extras_end()) {
      if (kv.first == "corr_anchors_used") used = std::atoi(kv.second.c_str());
      if (kv.first == "corr_anchors_stale") stale = std::atoi(kv.second.c_str());
    }
    return {used, stale};
  }
  const std::vector<graph::Prior>& priors() const { return live->corrector().graph().priors(); }
};

// Where T (turn, tx, ty) puts the odometry pose (x, y, h).
void moved(double turn, double tx, double ty, double x, double y, double h, double* ox, double* oy, double* oh) {
  *ox = std::cos(turn) * x - std::sin(turn) * y + tx;
  *oy = std::sin(turn) * x + std::cos(turn) * y + ty;
  *oh = h + turn;
}

void test_applying() {
  Rig r(true);
  r.station(1, 0, 0, 0);
  check(r.sight(10, 0.30, -0.10, 0.05), "applying: the keeper takes the sighting (the graph moves the frame)");
  r.station(12, 1.0, 0.2, 0.3);
  check(r.priors().size() == 1, "the next station carries it as a prior", static_cast<double>(r.priors().size()), 1);
  if (r.priors().size() == 1) {
    const graph::Prior& p = r.priors()[0];
    double x, y, h;
    moved(0.05, 0.30, -0.10, 1.0, 0.2, 0.3, &x, &y, &h);
    check(p.node == 1, "on that station's node", p.node, 1);
    check(std::fabs(p.x - x) < 1e-9 && std::fabs(p.y - y) < 1e-9 && std::fabs(p.h - h) < 1e-9, "at the place the sighting's transform gives it", p.x, x);
    check(p.has_h, "with the heading (the point was read)");
    check(std::fabs(p.sd_m - 0.07) < 1e-12, "and the sighting's own sd", p.sd_m, 0.07);
  }
  r.station(20, 2.0, 0.2, 0.3);
  check(r.priors().size() == 1, "used once: the station after has none", static_cast<double>(r.priors().size()), 1);
  const std::pair<int, int> a = r.anchors();
  check(a.first == 1 && a.second == 0, "one anchor used, none stale", a.first, 1);
}

void test_newest_wins() {
  Rig r(true);
  r.station(1, 0, 0, 0);
  r.sight(10, 0.30, 0.0, 0.0);
  r.sight(11, 0.50, 0.0, 0.0);
  r.station(12, 1.0, 0.0, 0.0);
  check(r.priors().size() == 1, "two sightings, one station: one prior", static_cast<double>(r.priors().size()), 1);
  if (!r.priors().empty()) check(std::fabs(r.priors()[0].x - 1.5) < 1e-9, "the newer sighting's", r.priors()[0].x, 1.5);
  check(r.anchors().first == 1, "one anchor used", r.anchors().first, 1);
}

void test_stale() {
  Rig r(true);
  r.station(1, 0, 0, 0);
  r.sight(10, 0.30, 0.0, 0.0);
  r.station(10 + 91, 1.0, 0.0, 0.0);
  check(r.priors().empty(), "a sighting 91 s old when the station comes: not used", static_cast<double>(r.priors().size()), 0);
  const std::pair<int, int> a = r.anchors();
  check(a.first == 0 && a.second == 1, "counted stale", a.second, 1);
  r.station(110, 2.0, 0.0, 0.0);
  check(r.priors().empty(), "and not kept for the station after", static_cast<double>(r.priors().size()), 0);
}

void test_shadow() {
  {
    Rig r(false);
    FrameOrigin worker_shift;  // the worker shifted the frame itself: this is the whole shift of the odometry frame now in force
    worker_shift.on = true;
    worker_shift.x = 0.20;
    worker_shift.y = 0.10;
    worker_shift.heading = 0.10;
    r.keeper->set_frame_shift(&worker_shift);
    r.station(1, 0, 0, 0);
    check(!r.sight(10, 0.30, -0.10, 0.05), "shadow: the keeper declines (the worker shifts the frame)");
    r.station(12, 1.0, 0.2, 0.3);
    check(r.priors().size() == 1, "the shadow graph still gets an anchor", static_cast<double>(r.priors().size()), 1);
    if (r.priors().size() == 1) {
      double x, y, h;
      moved(0.10, 0.20, 0.10, 1.0, 0.2, 0.3, &x, &y, &h);  // the worker's shift of the odometry pose, not the sighting's own transform
      const graph::Prior& p = r.priors()[0];
      check(std::fabs(p.x - x) < 1e-9 && std::fabs(p.y - y) < 1e-9 && std::fabs(p.h - h) < 1e-9, "the worker's whole shift, on the odometry pose", p.x, x);
    }
    check(r.anchors().first == 1, "one anchor used", r.anchors().first, 1);
  }
  {
    Rig r(false);  // no shift on (the worker has not moved the frame): nothing to anchor
    r.station(1, 0, 0, 0);
    r.sight(10, 0.30, -0.10, 0.05);
    r.station(12, 1.0, 0.2, 0.3);
    check(r.priors().empty(), "shadow with no shift of the frame: no anchor", static_cast<double>(r.priors().size()), 0);
    const std::pair<int, int> a = r.anchors();
    check(a.first == 0 && a.second == 0, "neither used nor stale", a.first, 0);
  }
}

void test_no_corrector() {
  Rig r(true, false);
  check(!r.sight(10, 0.30, 0.0, 0.0), "no corrector: the keeper declines and the worker shifts");
  r.station(12, 1.0, 0.0, 0.0);
  check(r.keeper->live() == nullptr, "and no corrector appears");
}

}  // namespace

int main() {
  test_applying();
  test_newest_wins();
  test_stale();
  test_shadow();
  test_no_corrector();
  if (failures == 0) std::puts("test_keeper_anchor: all passed");
  return failures == 0 ? 0 : 1;
}
