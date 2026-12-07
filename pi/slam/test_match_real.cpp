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
#include <string>
#include <vector>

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

}  // namespace

int main() {
  test_real_pairs();
  if (failures == 0) std::puts("test_match_real: all passed");
  return failures == 0 ? 0 : 1;
}
