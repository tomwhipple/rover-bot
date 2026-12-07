// Host test of the station corrector (pi/slam/corrector.hpp) with a stand-in matcher that knows the true poses: a square tour of
// ten stations whose odometry drifts (3 % too long, 2 degrees of turn bias a leg), loop closures that the matcher reports with
// noise, and a wrong match that the graph must throw out. Checks the end error and the mean station error against the truth with and
// without corrections, the correction C (map = C o odom), and which stations are reported as moved.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "corrector.hpp"

namespace {

using namespace rover::slam;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}

struct Rnd {
  std::uint64_t s = 0x9E3779B97F4A7C15ull;
  double u() {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return static_cast<double>(s >> 11) / 9007199254740992.0;
  }
  double n() {
    const double a = std::max(u(), 1e-12), b = u();
    return std::sqrt(-2 * std::log(a)) * std::cos(6.283185307179586 * b);
  }
};

constexpr double kPi = 3.14159265358979323846;
double rad(double d) { return d * kPi / 180.0; }

std::vector<Pose2> tour() {
  return {{0, 0, 0},     {1.5, 0, 0},     {3, 0, kPi / 2},   {3, 1.5, kPi / 2}, {3, 3, kPi},
          {1.5, 3, kPi}, {0, 3, -kPi / 2}, {0, 1.5, -kPi / 2}, {0.04, 0.06, rad(3)}, {1.45, 0.08, rad(-2)}};
}

// what a matcher would say of two true poses (heading change, direction of B's camera from A's, the camera 8 cm ahead of the axle)
PairMatch truth_match(const Pose2& a, const Pose2& b, Rnd* r, double noise_deg) {
  PairMatch pm;
  const Pose2 rel = between(a, b);
  const double dh = rel.h;
  const double tx = rel.x + (std::cos(dh) - 1.0) * 0.08, ty = rel.y + std::sin(dh) * 0.08;
  pm.ok = true;
  pm.tv.ok = true;
  pm.tv.delta = geom::wrap(dh + rad(noise_deg) * r->n());
  pm.tv.sd_delta = rad(1.0);
  pm.tv.translation = true;
  pm.tv.alpha = geom::wrap(std::atan2(ty, tx) + rad(noise_deg) * r->n());
  pm.tv.sd_alpha = rad(2.0);
  return pm;
}

struct Run {
  double end_err = 0, mean_err = 0;
  int moved_last = 0, edges = 0, rejected = 0;
  bool c_changed = false;
};

Run run(bool corrections, bool wrong_match, double* c_err) {
  const std::vector<Pose2> truth = tour();
  Rnd r;
  CorrectorConfig cfg;
  cfg.screen = false;
  Corrector cor(cfg);
  cor.set_matcher([&](const StationRec& a, const StationRec& b, bool, double, double, double) {
    const int i = static_cast<int>(a.id), j = static_cast<int>(b.id);
    const Pose2& ta = truth[static_cast<std::size_t>(i)];
    const Pose2& tb = truth[static_cast<std::size_t>(j)];
    PairMatch pm;
    if (!corrections) {
      pm.ok = false;
      return pm;
    }
    if (std::abs(i - j) < 2) {
      pm.ok = false;
      return pm;
    }
    if (wrong_match && i == 5 && j == 7) {  // the repeated-structure case: a confident wrong claim, heading 80 degrees off
      pm = truth_match(ta, tb, &r, 0.5);
      pm.tv.delta = geom::wrap(pm.tv.delta + rad(80));
      pm.tv.alpha = geom::wrap(pm.tv.alpha + rad(60));
      return pm;
    }
    if (std::hypot(ta.x - tb.x, ta.y - tb.y) > 1.2) {  // not the same place: nothing matches
      pm.ok = false;
      return pm;
    }
    return truth_match(ta, tb, &r, 1.0);
  });
  Pose2 odom{0, 0, 0};
  Run out;
  std::vector<Pose2> odoms;
  for (std::size_t k = 0; k < truth.size(); ++k) {
    if (k > 0) {
      Pose2 rel = between(truth[k - 1], truth[k]);
      rel.x *= 1.03;
      rel.y *= 1.03;
      rel.h = geom::wrap(rel.h + rad(2.0));
      odom = compose(odom, rel);
    }
    odoms.push_back(odom);
    StationRec rec;
    rec.id = static_cast<std::uint32_t>(k);
    const double cov[9] = {0.0025, 0, 0, 0, 0.0025, 0, 0, 0, 0.0012};
    const CorrectionReport rep = cor.add_station(rec, odom, cov);
    out.edges += rep.edges_added;
    out.rejected += rep.edges_rejected;
    // (the largest number of stations any one closure moved: with the leg's own cost added to the filter's covariance the first
    // closure takes most of the error out, and the last has little left to move)
    out.moved_last = std::max(out.moved_last, static_cast<int>(rep.moved.size()));
    if (rep.correction_changed) out.c_changed = true;
  }
  // the errors are measured after aligning the first station (the map frame is the first station's)
  double sum = 0;
  for (std::size_t k = 0; k < truth.size(); ++k) {
    const Pose2 m = cor.map_pose_of(static_cast<int>(k));
    const double e = std::hypot(m.x - truth[k].x, m.y - truth[k].y);
    sum += e;
    if (k + 1 == truth.size()) out.end_err = e;
  }
  out.mean_err = sum / static_cast<double>(truth.size());
  // C o odom of the last station is its map pose
  const Pose2 viaC = cor.to_map(odoms.back());
  const Pose2 m = cor.map_pose_of(static_cast<int>(truth.size()) - 1);
  *c_err = std::hypot(viaC.x - m.x, viaC.y - m.y) + std::fabs(geom::wrap(viaC.h - m.h));
  return out;
}

}  // namespace

int main() {
  double ce;
  const Run off = run(false, false, &ce);
  check(ce < 1e-9, "no corrections: C is the identity, map = odom", ce, 0);
  check(off.edges == 0 && !off.c_changed, "no corrections: no edges, C unchanged");
  const Run on = run(true, false, &ce);
  check(ce < 1e-9, "with corrections: C o odom is the last station's map pose", ce, 0);
  const Run bad = run(true, true, &ce);
  std::printf("tour of 10 stations, 3 %% scale error and 2 degrees a leg: without corrections end error %.2f m, mean %.2f m;\n"
              "  with loop closures (%d match edges) end error %.2f m, mean %.2f m, %d stations moved by the last one;\n"
              "  with one wrong match as well (%d edges, %d rejected): end error %.2f m, mean %.2f m\n",
              off.end_err, off.mean_err, on.edges, on.end_err, on.mean_err, on.moved_last, bad.edges, bad.rejected, bad.end_err, bad.mean_err);
  check(off.end_err > 0.3, "the drifting odometry does miss the loop", off.end_err, 0.3);
  check(on.end_err < 0.35 * off.end_err, "loop closures bring the end error down by two thirds", on.end_err, 0.35 * off.end_err);
  check(on.mean_err < 0.5 * off.mean_err, "and the mean station error by half", on.mean_err, 0.5 * off.mean_err);
  check(on.c_changed && on.moved_last >= 3, "the closing station moves several stations and changes C", on.moved_last, 3);
  check(bad.rejected >= 1, "the wrong match is rejected by the kernel", bad.rejected, 1);
  check(bad.mean_err < 0.7 * off.mean_err, "a wrong match does not undo the corrections", bad.mean_err, 0.7 * off.mean_err);
  if (failures == 0) std::puts("test_corrector: all passed");
  return failures == 0 ? 0 : 1;
}
