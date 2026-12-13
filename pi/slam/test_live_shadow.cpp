// Host test of the corrector as the real rover runs it in SHADOW (live_correction.hpp, rover-bot#45): every station goes through the corrector, the run's
// own record (corrections.csv, the corr_* lines for run.txt) says what the correction WOULD be, and the caller is told that nothing is applied.
// A stand-in matcher that knows the true poses, the same drifting tour as test_corrector.cpp, a sighting on the last station.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <unistd.h>
#include <vector>

#include "live_correction.hpp"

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

int columns(const std::string& line) {
  int n = 1;
  bool q = false;
  for (const char c : line) {
    if (c == '"') q = !q;
    if (c == ',' && !q) ++n;
  }
  return n;
}

}  // namespace

int main() {
  const char* base = std::getenv("TMPDIR");  // pi-test gives each test its own
  std::string tmpl = std::string(base != nullptr && *base != '\0' ? base : "/tmp") + "/test_live_shadowXXXXXX";
  const char* dir = mkdtemp(tmpl.data());
  if (dir == nullptr) return 1;
  const std::vector<Pose2> truth = tour();
  LiveCorrectionConfig cfg;
  cfg.apply = false;
  cfg.corr.screen = false;
  MapConfig mc;
  LiveCorrector lc(cfg, mc);
  check(!lc.applying(), "shadow: the corrector says it applies nothing");
  lc.set_matcher([&](const StationRec& a, const StationRec& b, bool, double, double, double) {
    PairMatch pm;
    const int i = static_cast<int>(a.id), j = static_cast<int>(b.id);
    const Pose2& ta = truth[static_cast<std::size_t>(i)];
    const Pose2& tb = truth[static_cast<std::size_t>(j)];
    if (std::abs(i - j) < 2 || std::hypot(ta.x - tb.x, ta.y - tb.y) > 1.2) return pm;
    const Pose2 rel = between(ta, tb);
    pm.ok = true;
    pm.tv.ok = true;
    pm.tv.delta = rel.h;
    pm.tv.sd_delta = rad(1.0);
    pm.tv.translation = true;
    pm.tv.alpha = std::atan2(rel.y + std::sin(rel.h) * 0.08, rel.x + (std::cos(rel.h) - 1.0) * 0.08);
    pm.tv.sd_alpha = rad(2.0);
    return pm;
  });
  const auto begin = lc.extras_begin(dir);
  check(!begin.empty() && begin[0].second == "shadow", "run.txt says the mode: shadow");
  Pose2 odom{0, 0, 0};
  double total_move = 0;
  for (std::size_t k = 0; k < truth.size(); ++k) {
    if (k > 0) {
      Pose2 rel = between(truth[k - 1], truth[k]);
      rel.x *= 1.03;
      rel.y *= 1.03;
      rel.h = geom::wrap(rel.h + rad(2.0));
      odom = compose(odom, rel);
    }
    Station st;
    st.id = static_cast<std::uint32_t>(k);
    st.t_stop_ns = static_cast<std::int64_t>(k) * 1000000000LL;
    st.t_end_ns = st.t_stop_ns + 500000000LL;
    st.x = odom.x;
    st.y = odom.y;
    st.heading = odom.h;
    st.cov[0] = st.cov[4] = 0.0025;
    st.cov[8] = 0.0012;
    HomeAnchor an;
    const HomeAnchor* ap = nullptr;
    if (k + 1 == truth.size()) {  // the sighting: the home fix's shift of the odometry frame that puts this station on the truth
      an.on_odom = true;
      an.turn = geom::wrap(truth[k].h - odom.h);
      const double c = std::cos(an.turn), s = std::sin(an.turn);
      an.tx = truth[k].x - (c * odom.x - s * odom.y);
      an.ty = truth[k].y - (s * odom.x + c * odom.y);
      an.heading = true;
      an.sd_m = 0.05;
      an.sd_h = rad(2);
      ap = &an;
    }
    const Pose2 hp = k + 1 == truth.size() ? truth[k] : odom;
    const LiveCorrector::Result r = lc.add_station(st, {}, ap, &hp);
    total_move += r.would_move_m;
  }
  const auto end = lc.extras_end();
  std::map<std::string, std::string> kv(end.begin(), end.end());
  std::printf("shadow tour: %s stations, %s accepted pairs, %s C changes, would move %s m in all (max %s), %s anchors used\n", kv["corr_stations"].c_str(), kv["corr_pairs_accepted"].c_str(),
              kv["corr_c_changes"].c_str(), kv["corr_would_move_total_m"].c_str(), kv["corr_would_move_max_m"].c_str(), kv["corr_anchors_used"].c_str());
  check(kv["corr_stations"] == "10", "10 stations counted");
  check(std::atoi(kv["corr_pairs_accepted"].c_str()) >= 2, "the loop closures are counted");
  check(kv["corr_anchors_used"] == "1", "the sighting is used once");
  check(std::atoi(kv["corr_c_changes"].c_str()) >= 1 && total_move > 0.01, "the record says the correction would have moved the map", total_move, 0.01);
  check(kv.count("corr_c_now") == 1, "run.txt carries the correction now");

  std::ifstream in(std::string(dir) + "/corrections.csv");
  check(static_cast<bool>(in), "corrections.csv is beside the run's records");
  std::string line;
  std::getline(in, line);
  const int ncol = columns(line);
  int rows = 0, bad = 0, s_rows = 0, p_rows = 0;
  while (std::getline(in, line)) {
    ++rows;
    if (columns(line) != ncol) ++bad;
    if (line[0] == 'S') ++s_rows;
    if (line[0] == 'P') ++p_rows;
  }
  check(bad == 0, "every row has the header's columns", bad, 0);
  check(s_rows == 10, "one S row for each station", s_rows, 10);
  check(p_rows >= 2, "and a P row for every candidate pair the matcher answered", p_rows, 2);
  std::remove((std::string(dir) + "/corrections.csv").c_str());
  rmdir(dir);
  if (failures == 0) std::puts("test_live_shadow: all passed");
  return failures == 0 ? 0 : 1;
}
