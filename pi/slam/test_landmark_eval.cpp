// Host test of the truth rule and the judging of pi/slam/landmark_eval.hpp (rover-bot#45): which stations have a truth and how well it is known,
// the blend between two sightings, the claim of a relative pose, and what counts as a wrong match (beyond the rule and beyond the truth's own sd).
#include <cmath>
#include <cstdio>
#include <vector>

#include "landmark_eval.hpp"

namespace {

using namespace rover::slam::lm;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}
double rad(double d) { return d * kPiL / 180.0; }

Sighting sight(double path, double tx, double ty, double turn_deg, bool heading) {
  Sighting s;
  s.path_m = path;
  s.tx = tx;
  s.ty = ty;
  s.turn = rad(turn_deg);
  s.heading = heading;
  return s;
}

}  // namespace

int main() {
  std::vector<Sighting> all = {sight(0, 0, 0, 0, false), sight(10, 1.0, 0.0, 0, true), sight(11, 1.0, 0.0, 0, true)};
  all[0].start = true;
  TruthRule rule;
  rule.max_path_m = 0.4;
  const Se2 raw{2, 0, 0};
  // the nearest sighting within the path rule carries its transform; a pose too far from every sighting has none
  const StationTruth a = truth_for(all, 10.2, raw, rule);
  check(a.have && std::fabs(a.pose.x - 3.0) < 1e-9, "a pose near a sighting is carried by its transform", a.pose.x, 3.0);
  check(a.heading_known, "its heading is known when the sighting read the point");
  check(!truth_for(all, 5.0, raw, rule).have, "a pose far from every sighting has no truth");
  const StationTruth st = truth_for(all, 0.1, raw, rule);
  check(st.have && !st.heading_known, "the start is a sighting of the place only (the heading is not a measurement)");
  check(st.sd_m < a.sd_m + 0.2, "and the sd grows with the path from the sighting");
  const StationTruth far_ = truth_for(all, 10.35, raw, rule);
  check(far_.sd_m > a.sd_m, "the farther by path, the less sure", far_.sd_m, a.sd_m);

  // between two sightings no more than interp_gap apart: the blend by path
  std::vector<Sighting> two = {sight(0, 0, 0, 0, true), sight(4, 0.4, 0, 0, true)};
  rule.interp_gap_m = 4.0;
  rule.max_path_m = 0.1;
  const StationTruth mid = truth_for(two, 2.0, Se2{1, 0, 0}, rule);
  check(mid.have && std::fabs(mid.pose.x - 1.2) < 1e-9, "halfway between two sightings the truth is halfway between their transforms", mid.pose.x, 1.2);
  rule.interp_gap_m = 3.0;
  check(!truth_for(two, 2.0, Se2{1, 0, 0}, rule).have, "sightings farther apart than the gap are not blended");

  // the claim of a relative pose and the judgement
  const Se2 rel = between_se2({0, 0, 0}, {1, 0, rad(10)});
  check(std::fabs(rel.x - 1) < 1e-12 && std::fabs(rel.h - rad(10)) < 1e-12, "between_se2");
  const RelClaim truth = claim_of({1, 0, rad(10)}, 0.08);
  const RelClaim odo = claim_of({1, 0.3, rad(14)}, 0.08);
  WrongRule wr;
  // a good match: 1 degree and 3 degrees off, sd 3 and 8 degrees
  const PairJudgement good = judge(true, true, false, false, truth.delta + rad(1), rad(3), truth.alpha + rad(3), rad(8), truth, odo, rad(4), rad(2), wr);
  check(good.ok && !good.wrong && !good.wrong_raw && good.heading_in_2sd && good.dir_in_2sd, "a match a degree off is right and within 2 sd");
  check(good.pulls_heading_right, "and it pulls the heading the right way from the odometry's 4 degrees");
  // a wrong one: 30 degrees off in direction
  const PairJudgement bad = judge(true, true, false, false, truth.delta, rad(3), truth.alpha + rad(60), rad(8), truth, odo, rad(4), rad(2), wr);
  check(bad.wrong && bad.wrong_raw && !bad.dir_in_2sd, "60 degrees off in direction is wrong", 0, 0);
  // an error over the rule but within what a poor truth can say is not called wrong
  const PairJudgement unsure = judge(true, true, false, false, truth.delta + rad(5), rad(3), truth.alpha, rad(8), truth, odo, rad(4), rad(4), wr);
  check(unsure.wrong_raw && !unsure.wrong, "5 degrees off against a truth good to 4 is over the rule but not called wrong");
  // heading only: no direction claimed, none judged
  const PairJudgement ho = judge(true, true, true, false, truth.delta, rad(3), 1.0, rad(8), truth, odo, rad(4), rad(2), wr);
  check(!ho.claims_dir && ho.err_alpha == 0, "heading only: no direction judged");

  // the bins
  Bin b;
  b.add(good);
  b.add(bad);
  b.add(judge(false, false, false, false, 0, 1, 0, 1, truth, odo, 0.1, 0.1, wr));
  check(b.tried == 3 && b.accepted == 2 && b.right == 1 && b.wrong == 1 && b.within_2sd == 1, "the bin counts tried, accepted, right, wrong, within 2 sd", b.accepted, 2);
  check(baseline_bin(0.2) == 0 && baseline_bin(0.5) == 1 && baseline_bin(1.0) == 2 && baseline_bin(2.0) == 3, "baseline bins 0.3 / 0.7 / 1.5 m");
  check(view_bin(rad(10)) == 0 && view_bin(rad(20)) == 1 && view_bin(rad(45)) == 2 && view_bin(rad(90)) == 3, "view bins 15 / 30 / 60 degrees");
  if (failures == 0) std::puts("test_landmark_eval: all passed");
  return failures == 0 ? 0 : 1;
}
