// Host test of the station matcher on REAL keyframes with a real truth (docs/2026-12-07-match-real.md): the features (not the pictures) of nine
// keyframes of floor-02 and floor-03 (three stations of three keyframes, pans -23, 0 and +23, the printed board's area masked out of the corners:
// pi/slam/testdata/match-real/keyframes.rkf, 197 KB, written by slam-match-real --export), and the true relative poses of the three stations from the
// printed board (tools/match_real_truth.py: the body's pose in the floor frame, 0.2 to 0.5 degree and 12 to 23 mm). The matcher, through the head's
// measured mount (slam_cam_mount = pan), must accept each pair with a heading within 1 degree of the truth and claim no more than the sd floor allows;
// the direction, where it claims one, is held to the truth's own uncertainty (the baselines are 4 to 12 cm: the truth says it to 10 to 40 degrees).
// Plain C++ (no OpenCV): the descriptors are read from the file.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "corrector.hpp"
#include "keyframe_features_io.hpp"
#include "match_truth.hpp"
#include "station_match.hpp"

namespace {

using namespace rover::slam;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}

constexpr double kRad = 3.14159265358979323846 / 180.0;
double deg(double r) { return r / kRad; }

std::string data_path() {
  const char* env = std::getenv("ROVERSLAM_TESTDATA_DIR");
  if (env != nullptr && *env != 0) return std::string(env) + "/match-real/keyframes.rkf";
  std::string f = __FILE__;  // the compile command's path: pi/slam/test_match_real.cpp, relative to the repository's root
  const std::size_t s = f.find_last_of('/');
  return (s == std::string::npos ? std::string(".") : f.substr(0, s)) + "/testdata/match-real/keyframes.rkf";
}

StationRec station(const std::vector<StoredKeyframe>& all, int group, int screen_features) {
  StationRec r;
  r.id = static_cast<std::uint32_t>(group);
  for (const StoredKeyframe& s : all) {
    if (s.group != group) continue;
    KeyframeFeat k;
    k.pan_rad = static_cast<double>(s.pan_deg) * kRad;
    k.width = s.width;
    k.height = s.height;
    k.pts = s.pts;
    k.desc = s.desc;
    r.kf.push_back(std::move(k));
  }
  r.finish(screen_features);
  return r;
}

// The body's pose in the floor frame (m, m, degrees) with its sd (mm, degrees): windows.tsv of tools/match_real_truth.py.
struct Truth {
  int group;
  double x, y, yaw_deg, sd_mm, sd_deg;
};
const Truth kTruth[3] = {{0, -0.86286, 0.23037, 0.519, 22.7, 0.47}, {7, -0.78028, 0.23193, -5.378, 12.6, 0.21}, {9, -0.74306, 0.23698, -9.355, 15.1, 0.21}};

void test_real_pairs() {
  std::vector<StoredKeyframe> all;
  if (!read_keyframe_features(data_path(), &all)) {
    check(false, "the real keyframes' features are readable");
    return;
  }
  check(all.size() == 9, "nine keyframes", static_cast<double>(all.size()), 9);
  StationMatchParams level;
  level.cam.f = 632.0;
  StationMatchParams mounted = level;  // the head's measured mount: pi/rover.conf's slam_mount_*
  mounted.mounted = true;
  mounted.mount.axis_pitch = -2.0 * kRad;
  mounted.mount.axis_roll = -0.2 * kRad;
  mounted.mount.mount_pitch = -2.7 * kRad;
  mounted.mount.mount_roll = 2.3 * kRad;
  mounted.mount.gain = 1.016;
  mounted.mount.lens_ahead_m = 0.05;
  mounted.mount.pivot_height_m = 0.165;
  MatchScratch sc;
  double err_level = 0, err_mounted = 0;
  int n_level_ok = 0;
  for (int a = 0; a < 3; ++a)
    for (int b = a + 1; b < 3; ++b) {
      const StationRec ra = station(all, kTruth[a].group, mounted.screen_features), rb = station(all, kTruth[b].group, mounted.screen_features);
      check(ra.kf.size() == 3 && rb.kf.size() == 3, "three keyframes a station", static_cast<double>(ra.kf.size()), 3);
      twin::TruthRow ta, tb;
      ta.x = kTruth[a].x;
      ta.y = kTruth[a].y;
      ta.yaw = kTruth[a].yaw_deg * kRad;
      tb.x = kTruth[b].x;
      tb.y = kTruth[b].y;
      tb.yaw = kTruth[b].yaw_deg * kRad;
      const twin::TruePair tp = twin::true_pair(ta, tb, mounted.sweep.head_ahead_m);
      const double sd_true = std::hypot(kTruth[a].sd_deg, kTruth[b].sd_deg);
      const PairMatch pm = match_pair(ra, rb, mounted, &sc, false, 0, 0, 0);
      std::printf("pair %d>%d: true delta %+.2f deg, baseline %.3f m; mounted: %s %s, delta %+.2f (sd %.2f), %d inliers, span %.0f\n", kTruth[a].group, kTruth[b].group, deg(tp.delta),
                  tp.cam_len, pm.ok ? "accepted" : "refused", pm.ok ? "" : pm.why, deg(pm.tv.delta), deg(pm.tv.sd_delta), pm.tv.n_inliers, pm.tv.az_span_deg);
      check(pm.ok, "a real pair with a board's truth is accepted through the head's mount");
      if (pm.ok) {
        const double ed = deg(twin::wrap_pi(pm.tv.delta - tp.delta));
        check(std::fabs(ed) < 1.0, "the heading within 1 degree of the board's truth", ed, 0);
        check(deg(pm.tv.sd_delta) >= 1.99, "the claimed heading sd is at least the 2 degree floor", deg(pm.tv.sd_delta), 2.0);
        check(std::fabs(ed) < 2.0 * std::hypot(deg(pm.tv.sd_delta), sd_true), "the heading within 2 claimed sd", ed, deg(pm.tv.sd_delta));
        err_mounted += std::fabs(ed);
        if (pm.tv.translation) {
          const double ea = deg(twin::wrap_pi(pm.tv.alpha - tp.cam_alpha));
          const double sd_alpha_true = deg(std::atan2(std::hypot(kTruth[a].sd_mm, kTruth[b].sd_mm) * 1e-3, tp.cam_len));
          check(deg(pm.tv.sd_alpha) >= 4.99, "the claimed direction sd is at least the 5 degree floor", deg(pm.tv.sd_alpha), 5.0);
          check(std::fabs(ea) < 3.0 * std::hypot(deg(pm.tv.sd_alpha), sd_alpha_true), "the direction within 3 sd of claimed and truth together", ea, deg(pm.tv.sd_alpha));
        }
      }
      if (pm.ok) {  // the odometry gate (station_match.hpp odometry_disagrees): the estimate at the truth agrees; one 15 degrees off in heading does not
        const PairMatch at_truth = match_pair(ra, rb, mounted, &sc, true, tp.delta, tp.dx, tp.dy);
        check(at_truth.ok, "the estimate at the board's truth: still accepted");
        const PairMatch turned = match_pair(ra, rb, mounted, &sc, true, tp.delta + 15.0 * kRad, tp.dx, tp.dy);
        check(!turned.ok && std::strcmp(turned.why, "heading disagrees with the estimate's") == 0, "an estimate 15 degrees off in heading: refused by the odometry gate");
        StationMatchParams off = mounted;
        off.odo_gate = false;
        check(match_pair(ra, rb, off, &sc, true, tp.delta + 15.0 * kRad, tp.dx, tp.dy).ok, "the same with the gate off: accepted");
      }
      const PairMatch pl = match_pair(ra, rb, level, &sc, false, 0, 0, 0);
      std::printf("          level: %s %s, delta %+.2f (sd %.2f), %d inliers, span %.0f\n", pl.ok ? "accepted" : "refused", pl.ok ? "" : pl.why, deg(pl.tv.delta), deg(pl.tv.sd_delta),
                  pl.tv.n_inliers, pl.tv.az_span_deg);
      if (pl.ok) {
        ++n_level_ok;
        err_level += std::fabs(deg(twin::wrap_pi(pl.tv.delta - tp.delta)));
      }
    }
  std::printf("heading error summed over the pairs: mounted %.2f deg, level %.2f deg (level accepted %d of 3)\n", err_mounted, err_level, n_level_ok);
  // (three pairs: on the whole table of 136, docs/2026-12-07-match-real.md, the board masked out, the mount takes the accepted pairs from 10 to 24 and the worst heading error from 6.5 to 2.8 degrees)
  check(n_level_ok < 3 || err_mounted <= err_level, "the head's mount does no worse than the level camera on these pairs", err_mounted, err_level);
}

// The fix gate on the same REAL keyframes (docs/2026-12-08-pose-corrections.md): the three stations enter a Corrector as the filter would have them
// (the board's true poses as the odometry's, so the right answer is "no correction"); each accepted pair is offered to the gate and whatever
// passes must be true (the stations are 4 to 12 cm apart: a place fix is right) and its innovation tiny. The same pairs with the odometry 0.9 m
// away from the truth (a pose that has drifted: the covariance says so) must be refused by the gate: "too far from the odometry's idea of the place"
// against a small covariance, and passed against one that says the pose is lost.
void test_real_fix_gate() {
  std::vector<StoredKeyframe> all;
  if (!read_keyframe_features(data_path(), &all)) {
    check(false, "the real keyframes' features are readable (fix gate)");
    return;
  }
  StationMatchParams mounted;
  mounted.cam.f = 632.0;
  mounted.mounted = true;
  mounted.mount.axis_pitch = -2.0 * kRad;
  mounted.mount.axis_roll = -0.2 * kRad;
  mounted.mount.mount_pitch = -2.7 * kRad;
  mounted.mount.mount_roll = 2.3 * kRad;
  mounted.mount.gain = 1.016;
  mounted.mount.lens_ahead_m = 0.05;
  mounted.mount.pivot_height_m = 0.165;
  for (int pass = 0; pass < 3; ++pass) {
    CorrectorConfig cfg;
    cfg.screen = false;
    cfg.match = mounted;
    cfg.fix.enabled = true;
    cfg.fix.min_inliers = 100;  // (the matcher's inliers over the keyframe pairs of a station: 109 to 357 on the real windows)
    cfg.fix.min_cells = 20;
    cfg.fix.min_kf_pairs = 1;
    cfg.fix.min_az_span_deg = 60;
    Corrector cor(cfg);
    const double off = pass == 0 ? 0.0 : 0.9;                   // the odometry's error along x
    const double pvar = pass == 2 ? 1.5 * 1.5 : 0.1 * 0.1;      // the covariance it states
    int offered = 0, passed = 0, wrong = 0;
    double worst_innov = 0;
    std::string reasons;
    Pose2 first_true;
    for (int k = 0; k < 3; ++k) {
      StationRec rec = station(all, kTruth[k].group, mounted.screen_features);
      const Pose2 tp{kTruth[k].x, kTruth[k].y, kTruth[k].yaw_deg * kRad};
      if (k == 0) first_true = tp;
      // odometry: the truth in the first station's frame, drifted from the second station on
      const double c0 = std::cos(-first_true.h), s0 = std::sin(-first_true.h);
      const double dx = tp.x - first_true.x, dy = tp.y - first_true.y;
      const Pose2 odom{c0 * dx - s0 * dy + (k == 2 ? off : 0.0), s0 * dx + c0 * dy, geom::wrap(tp.h - first_true.h)};
      const double cov[9] = {pvar, 0, 0, 0, pvar, 0, 0, 0, 0.0004};
      const CorrectionReport rep = cor.add_station(rec, odom, cov);
      for (const PairLog& p : rep.pairs) {
        if (!p.ok) continue;
        ++offered;
        if (p.fix == 1) {
          ++passed;
          if (!(p.heading_only || p.rotation_only)) ++wrong;
        } else {
          reasons += std::string(" [") + p.fix_why + "]";
        }
      }
      if (rep.have_fix) {
        const PoseFixRow* rows = rep.fix.rows;
        for (int r = 0; r < rep.fix.n; ++r) worst_innov = std::max(worst_innov, std::fabs(rows[r].innov));
      }
    }
    std::printf("fix gate on the real stations, odometry %.1f m off, stated sd %.2f m: %d accepted pairs, %d pass, worst innovation %.3f;%s\n", off, std::sqrt(pvar), offered, passed,
                worst_innov, reasons.c_str());
    check(offered >= 2, "the real pairs are accepted by the matcher", offered, 2);
    check(wrong == 0, "nothing passes the gate that says a place for a pair with parallax", wrong, 0);
    if (pass == 0) {
      check(passed >= 1, "the right odometry: a real pair passes the gate", passed, 1);
      check(worst_innov < 0.12, "and its correction is small (the stations are 4 to 12 cm apart)", worst_innov, 0.12);
    } else if (pass == 1) {
      check(passed == 0, "a pose 0.9 m from where the picture says, sd 0.1 m: refused", passed, 0);
    } else {
      check(passed >= 1, "the same 0.9 m against a lost pose's sd: the picture finds it", passed, 1);
    }
  }
}

}  // namespace

int main() {
  test_real_pairs();
  test_real_fix_gate();
  if (failures == 0) std::puts("test_match_real: all passed");
  return failures == 0 ? 0 : 1;
}
