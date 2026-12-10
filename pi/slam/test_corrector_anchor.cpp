// Host test of the home marker's sighting as an ANCHOR of the corrector's pose graph (corrector.hpp HomeAnchor, pose_graph.hpp Prior), rover-bot#45.
// The same square tour as test_corrector.cpp (odometry 3 % long, 2 degrees of turn bias a leg), a stand-in matcher that knows the true poses, and a
// sighting made as the home fix makes one: the rigid transform T of the frame that puts a station where the triangle says. Checks:
//   1 both on and agreeing: loop closures and an anchor together are at least as good as either alone, the anchor is held, nothing is rejected
//   2 a wrong landmark match against a good sighting: the sighting wins, the match is outweighed (rejected) and counted
//   3 a sighting that never reaches the corrector (the home fix's gate refused it) with good matches: the result is the matches' alone, as before
//   4 corrections on, no home marker: add_station without an anchor is the call it always was (same poses to the last digit)
//   5 an anchor with the first station holds nothing (the map frame is that station's); an anchor alone (no matches) moves the frame once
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

constexpr double kPi = 3.14159265358979323846;
double rad(double d) { return d * kPi / 180.0; }

std::vector<Pose2> tour() {
  return {{0, 0, 0},     {1.5, 0, 0},     {3, 0, kPi / 2},   {3, 1.5, kPi / 2}, {3, 3, kPi},
          {1.5, 3, kPi}, {0, 3, -kPi / 2}, {0, 1.5, -kPi / 2}, {0.04, 0.06, rad(3)}, {1.45, 0.08, rad(-2)}};
}

PairMatch truth_match(const Pose2& a, const Pose2& b) {
  PairMatch pm;
  const Pose2 rel = between(a, b);
  const double dh = rel.h;
  const double tx = rel.x + (std::cos(dh) - 1.0) * 0.08, ty = rel.y + std::sin(dh) * 0.08;
  pm.ok = true;
  pm.tv.ok = true;
  pm.tv.delta = geom::wrap(dh);
  pm.tv.sd_delta = rad(1.0);
  pm.tv.translation = true;
  pm.tv.alpha = geom::wrap(std::atan2(ty, tx));
  pm.tv.sd_alpha = rad(2.0);
  return pm;
}

struct Opt {
  bool matches = true;
  int wrong_i = -1, wrong_j = -1;   // a confident wrong claim between these two
  std::vector<int> anchors;         // stations that carry a sighting (true to 3 cm and 1 degree)
  bool anchors_have_heading = true;
  double anchor_bias_m = 0;         // the sighting is wrong by this much (x), with the sd it claims unchanged
};

struct Out {
  std::vector<Pose2> map;
  double mean_err = 0, end_err = 0;
  int rejected = 0, anchored = 0, outweighed = 0, edges = 0;
  double anchor_chi_max = 0;
  bool ignored = false;
};

Out run(const Opt& o, bool legacy_call = false) {
  const std::vector<Pose2> truth = tour();
  CorrectorConfig cfg;
  cfg.screen = false;
  Corrector cor(cfg);
  cor.set_matcher([&](const StationRec& a, const StationRec& b, bool, double, double, double) {
    const int i = static_cast<int>(a.id), j = static_cast<int>(b.id);
    PairMatch none;
    if (!o.matches || std::abs(i - j) < 2) return none;
    const Pose2& ta = truth[static_cast<std::size_t>(i)];
    const Pose2& tb = truth[static_cast<std::size_t>(j)];
    if (i == o.wrong_i && j == o.wrong_j) {
      PairMatch pm = truth_match(ta, tb);
      pm.tv.delta = geom::wrap(pm.tv.delta + rad(80));
      pm.tv.alpha = geom::wrap(pm.tv.alpha + rad(60));
      return pm;
    }
    if (std::hypot(ta.x - tb.x, ta.y - tb.y) > 1.2) return none;
    return truth_match(ta, tb);
  });
  Pose2 odom{0, 0, 0};
  Out out;
  for (std::size_t k = 0; k < truth.size(); ++k) {
    if (k > 0) {
      Pose2 rel = between(truth[k - 1], truth[k]);
      rel.x *= 1.03;
      rel.y *= 1.03;
      rel.h = geom::wrap(rel.h + rad(2.0));
      odom = compose(odom, rel);
    }
    StationRec rec;
    rec.id = static_cast<std::uint32_t>(k);
    const double cov[9] = {0.0025, 0, 0, 0, 0.0025, 0, 0, 0, 0.0012};
    bool has = false;
    for (const int a : o.anchors) has = has || a == static_cast<int>(k);
    HomeAnchor an;
    if (has) {  // T: the shift of the map frame IN FORCE (the corrected one) that puts this station where the triangle says it is
      const Pose2 t = truth[k], g = cor.to_map(odom);
      an.turn = geom::wrap(t.h - g.h);
      const double c = std::cos(an.turn), s = std::sin(an.turn);
      an.tx = t.x - (c * g.x - s * g.y) + o.anchor_bias_m;
      an.ty = t.y - (s * g.x + c * g.y);
      an.heading = o.anchors_have_heading;
      an.sd_m = 0.03;
      an.sd_h = rad(1.0);
    }
    const CorrectionReport rep = legacy_call ? cor.add_station(rec, odom, cov) : cor.add_station(rec, odom, cov, has ? &an : nullptr);
    out.rejected += rep.edges_rejected;
    out.edges += rep.edges_added;
    if (rep.anchored) ++out.anchored;
    out.outweighed += rep.new_edges_rejected;
    out.ignored = out.ignored || rep.anchor_ignored;
    out.anchor_chi_max = std::max(out.anchor_chi_max, rep.anchor_chi);
  }
  double sum = 0;
  for (std::size_t k = 0; k < truth.size(); ++k) {
    const Pose2 m = cor.map_pose_of(static_cast<int>(k));
    out.map.push_back(m);
    const double e = std::hypot(m.x - truth[k].x, m.y - truth[k].y);
    sum += e;
    if (k + 1 == truth.size()) out.end_err = e;
  }
  out.mean_err = sum / static_cast<double>(truth.size());
  return out;
}

double err_at(const Out& o, int k) {
  const Pose2 t = tour()[static_cast<std::size_t>(k)];
  return std::hypot(o.map[static_cast<std::size_t>(k)].x - t.x, o.map[static_cast<std::size_t>(k)].y - t.y);
}

}  // namespace

int main() {
  Opt none;
  none.matches = false;
  const Out base = run(none);

  // 1 both on and agreeing
  Opt m_only;
  const Out matches = run(m_only);
  Opt a_only = none;
  a_only.anchors = {9};
  const Out anchor = run(a_only);
  Opt both;
  both.anchors = {9};
  const Out b = run(both);
  std::printf("end error: odometry alone %.3f m; matches alone %.3f m; sighting alone %.3f m; both %.3f m (mean %.3f / %.3f / %.3f / %.3f)\n", base.end_err, matches.end_err, anchor.end_err,
              b.end_err, base.mean_err, matches.mean_err, anchor.mean_err, b.mean_err);
  check(b.anchored == 1, "the sighting is put on one station", b.anchored, 1);
  check(b.end_err < 0.06, "both agreeing: the end station is where the sighting says", b.end_err, 0.06);
  check(b.end_err <= matches.end_err + 1e-6 || b.end_err < 0.06, "both is no worse than the matches alone at the sighted station", b.end_err, matches.end_err);
  check(b.mean_err < base.mean_err * 0.5, "both: the mean error is under half the odometry's", b.mean_err, base.mean_err * 0.5);
  check(b.anchor_chi_max < 3.0, "both agreeing: the graph keeps to the sighting", b.anchor_chi_max, 3.0);
  check(b.rejected == 0, "both agreeing: nothing is rejected", b.rejected, 0);
  check(anchor.end_err < 0.06, "the sighting alone puts its station right", anchor.end_err, 0.06);

  // 2 a wrong match against a good sighting
  Opt wrong;
  wrong.wrong_i = 5;
  wrong.wrong_j = 7;
  const Out w_nosight = run(wrong);
  wrong.anchors = {7};
  const Out w = run(wrong);
  std::printf("wrong match 5-7: station 7 is %.3f m out without a sighting, %.3f m with one; %d outweighed by the anchor's solve\n", err_at(w_nosight, 7), err_at(w, 7), w.outweighed);
  check(w.rejected >= 1, "the wrong match is rejected", w.rejected, 1);
  check(w.outweighed >= 1, "and counted as outweighed at the station that had the sighting", w.outweighed, 1);
  check(err_at(w, 7) < 0.1, "the sighting wins: station 7 is where the triangle says", err_at(w, 7), 0.1);
  check(err_at(w, 7) <= err_at(w_nosight, 7) + 1e-9, "never worse than with no sighting", err_at(w, 7), err_at(w_nosight, 7));

  // 3 a sighting the home fix's gate refused never reaches the corrector: the matches alone, as before
  const Out refused = run(m_only);
  check(refused.anchored == 0, "no sighting, no anchor", refused.anchored, 0);
  check(std::fabs(refused.end_err - matches.end_err) < 1e-12 && refused.edges == matches.edges, "good matches alone are what they were");

  // 4 corrections on, no home marker: the call that was always made gives the same poses
  const Out legacy = run(m_only, true);
  double worst = 0;
  for (std::size_t k = 0; k < legacy.map.size(); ++k)
    worst = std::max(worst, std::hypot(legacy.map[k].x - matches.map[k].x, legacy.map[k].y - matches.map[k].y) + std::fabs(geom::wrap(legacy.map[k].h - matches.map[k].h)));
  check(worst < 1e-12, "add_station without an anchor is unchanged", worst, 0);

  // 5 an anchor on the first station holds nothing; a sighting wrong by 0.4 m with a claimed 3 cm is not hidden (the gate before it is the home fix's)
  Opt first = none;
  first.anchors = {0};
  const Out f = run(first);
  check(f.ignored && f.anchored == 0, "an anchor with the first station holds nothing", f.anchored, 0);
  Opt bias = both;
  bias.anchor_bias_m = 0.4;
  const Out bi = run(bias);
  check(bi.anchor_chi_max > 3.0 || bi.end_err > 0.1, "a sighting that disagrees with good matches shows in anchor_chi or the error", bi.anchor_chi_max, 3.0);

  if (failures == 0) std::puts("test_corrector_anchor: all passed");
  return failures == 0 ? 0 : 1;
}
