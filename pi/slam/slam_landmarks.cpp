// slam-landmarks: can landmark (keyframe) matching be trusted to correct the rover's position? (rover-bot#45, docs/2026-12-10-landmark-matching-real.md)
// Two tables from the recordings of ONE map's runs, in order, with the home marker (the yellow triangle at the map's origin) as the judge:
//
//   truth     every pair of stations that has a truth (lm::truth_for: made from agreeing sightings of the triangle) is matched by the real matcher as the
//             corrector would match it (the odometry's own relative pose as the prior) and judged against the true relative pose, by baseline and
//             view-angle difference; what the accepted pairs say about the drift; why the others were refused.
//   triangle  the corrector (corrector.hpp, as roverslam builds it) fed the stations in order, corrections ON, the home fix never seen by it: the
//             triangle's apparent distance from (0, 0) per run, with and without the corrections, the corrections' sizes, the wrong-way ones, the cost.
//
//   slam-landmarks DIR [DIR ...] [--conf FILE] [--what truth,triangle] [--out DIR] [--threads N] [--max-path M] [--pose-fix on]
//
// The stations are made the way roverslam makes them (station.hpp, keyframe.hpp, the ORB describer), from the recording's own frames and States, but with
// the pose the LIVE filter had (odom.csv): the filter ran as one process across the runs, so its pose is carried over, which a fresh replay would not
// be. It reads; it never writes into a recording.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <memory>
#include <numeric>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "corrector.hpp"
#include "corrector_setup.hpp"
#include "home_fix_replay.hpp"
#include "keyframe_collect.hpp"
#include "landmark_eval.hpp"
#include "map_service.hpp"
#include "orb_describer.hpp"
#include "station_feed.hpp"
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
#include "tj_decoder.hpp"
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
#include "jpeg_decoder.hpp"
#endif

namespace {

using namespace rover::slam;
using rover::slam::lm::deg;

using Clock = std::chrono::steady_clock;
double ms_since(Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); }

// ---- the live filter's poses (odom.csv) as FrameResults ----
bool load_odom(const std::string& path, std::map<std::int64_t, OdomOut>* out) {
  std::ifstream f(path);
  if (!f) return false;
  std::string line;
  if (!std::getline(f, line)) return false;
  std::map<std::string, int> col;
  {
    std::stringstream ss(line);
    std::string n;
    int c = 0;
    while (std::getline(ss, n, ',')) col[n] = c++;
  }
  for (const char* need : {"t_ns", "x_mm", "y_mm", "heading_deg", "sd_x_mm", "sd_y_mm", "sd_heading_deg", "cov_xy_mm2", "v_mps", "w_dps", "flags", "driven"})
    if (col.count(need) == 0) return false;
  while (std::getline(f, line)) {
    std::vector<double> v;
    std::stringstream ss(line);
    std::string cell;
    while (std::getline(ss, cell, ',')) v.push_back(std::strtod(cell.c_str(), nullptr));
    if (v.size() < col.size()) continue;
    OdomOut o;
    o.valid = true;
    o.t_ns = static_cast<std::int64_t>(std::strtoll(line.c_str(), nullptr, 10));
    o.x = v[static_cast<std::size_t>(col["x_mm"])] / 1000.0;
    o.y = v[static_cast<std::size_t>(col["y_mm"])] / 1000.0;
    o.heading = v[static_cast<std::size_t>(col["heading_deg"])] * kPi / 180.0;
    const double sx = v[static_cast<std::size_t>(col["sd_x_mm"])] / 1000.0, sy = v[static_cast<std::size_t>(col["sd_y_mm"])] / 1000.0;
    const double sh = v[static_cast<std::size_t>(col["sd_heading_deg"])] * kPi / 180.0;
    o.pose_cov[0] = sx * sx;
    o.pose_cov[4] = sy * sy;
    o.pose_cov[8] = sh * sh;
    o.pose_cov[1] = o.pose_cov[3] = v[static_cast<std::size_t>(col["cov_xy_mm2"])] * 1e-6;
    o.v = v[static_cast<std::size_t>(col["v_mps"])];
    o.w = v[static_cast<std::size_t>(col["w_dps"])] * kPi / 180.0;
    o.flags = static_cast<std::uint32_t>(v[static_cast<std::size_t>(col["flags"])]);
    o.driven = v[static_cast<std::size_t>(col["driven"])] != 0;
    o.t_ns = static_cast<std::int64_t>(v[static_cast<std::size_t>(col["t_ns"])]);
    (*out)[o.t_ns] = o;
  }
  return !out->empty();
}

struct Collected {
  std::vector<CollectedStation> st;
  std::vector<int> run;  // per station
  std::uint64_t frames = 0, states = 0;
  double orb_ms_total = 0;
  std::size_t keyframes = 0;
  double seconds = 0;
};

// The stations of all the runs, from one detector across them (the live process had one), the keyframes chosen and described as the keeper does.
bool collect_all(const std::vector<std::string>& dirs, GreyDecoder* dec, const CoreConfig& core, int pan_tau_ms, const StationMatchParams& mp, Collected* out) {
  const auto t0 = Clock::now();
  StationConfig sc;
  sc.pan_sign = core.pan_sign;
  sc.no_range = true;  // slam_range_sensor = camera on these runs (run.txt range_sensor=camera)
  sc.sweep_span_deg = 80.0;
  std::unique_ptr<KeyframeDescriber> describer = make_orb_describer(500);
  KeyframeRule rule;
  rule.pan_lag_ns = map_config_from(core).pan_lag_ns;
  rule.pan_tau_ns = static_cast<std::int64_t>(pan_tau_ms) * 1000000LL;
  StationMatchParams m2 = mp;
  m2.sweep.pan_lag_ns = rule.pan_lag_ns;
  m2.sweep.pan_tau_ns = rule.pan_tau_ns;
  KeyframeCollector collector(dec, describer.get(), rule, m2);
  struct Null : ResultSink {
    void on_result(const FrameResult&) override {}
  } null_sink;
  StationFeed feed(sc, &null_sink, nullptr);
  feed.set_listener(&collector);
  std::vector<unsigned char> grey(kMaxGrey);
  for (std::size_t r = 0; r < dirs.size(); ++r) {
    std::map<std::int64_t, OdomOut> odom;
    if (!load_odom(dirs[r] + "/odom.csv", &odom)) {
      std::fprintf(stderr, "slam-landmarks: %s: no usable odom.csv\n", dirs[r].c_str());
      return false;
    }
    rover::RecordingReader rd;
    std::string err;
    if (!rd.open(dirs[r], err)) {
      std::fprintf(stderr, "slam-landmarks: %s: %s\n", dirs[r].c_str(), err.c_str());
      return false;
    }
    rover::Item it;
    std::uint64_t index = 0;
    const std::size_t before = collector.stations().size();
    while (rd.next(it)) {
      if (it.is_frame) {
        ++out->frames;
        int w = 0, h = 0;
        if (!dec->decode_half_grey(it.data, it.size, grey.data(), grey.size(), &w, &h)) continue;
        collector.on_frame(it.boot_ns, it.data, it.size, grey.data(), w, h);
        const auto p = odom.find(it.boot_ns);
        if (p == odom.end()) continue;
        FrameResult fr;
        fr.t_ns = it.boot_ns;
        fr.index = index++;
        fr.odom = p->second;
        feed.on_result(fr);
      } else if (it.kind == kEvState) {
        BusState s;
        if (decode_state(it.data, it.size, &s)) {
          ++out->states;
          feed.on_state(it.boot_ns, s);
        }
      }
    }
    if (r + 1 == dirs.size()) feed.finish();
    for (std::size_t k = before; k < collector.stations().size(); ++k) out->run.push_back(static_cast<int>(r));
  }
  out->st = std::move(collector.stations());
  for (const CollectedStation& cs : out->st) {
    out->orb_ms_total += cs.orb_ms_total;
    out->keyframes += cs.rec.kf.size();
  }
  out->seconds = ms_since(t0) / 1000.0;
  return true;
}

// ---- the timeline: every frame of every run, with the path driven ----
struct Timeline {
  std::vector<std::int64_t> t;
  std::vector<double> x, y, h, path;
  std::vector<int> run;
  std::size_t at(std::int64_t tn) const {
    const auto it = std::lower_bound(t.begin(), t.end(), tn);
    if (it == t.end()) return t.size() - 1;
    return static_cast<std::size_t>(it - t.begin());
  }
};

struct Stat {
  double sum = 0, mx = 0;
  int n = 0;
  void add(double v) {
    sum += v;
    mx = std::max(mx, v);
    ++n;
  }
  double mean() const { return n > 0 ? sum / n : 0.0; }
};

double median_of(std::vector<double> v) {
  if (v.empty()) return 0;
  std::sort(v.begin(), v.end());
  return v[v.size() / 2];
}

const char* kBaseNames[4] = {"0-0.3 m", "0.3-0.7 m", "0.7-1.5 m", "over 1.5 m"};
const char* kViewNames[4] = {"0-15 deg", "15-30 deg", "30-60 deg", "over 60 deg"};

void print_bin_header() {
  std::printf("  %-12s %6s %5s %5s %5s %5s %5s | %7s %7s %6s | %s\n", "", "tried", "acc", "right", "wrong", "wrRaw", "in2sd", "worstHd", "worstDr", "nDir", "pull: heading right/wrong, dir right/wrong; error odometry -> match (deg, mean)");
}
void print_bin(const char* name, const lm::Bin& b) {
  std::printf("  %-12s %6d %5d %5d %5d %5d %5d | %7.1f %7.1f %6d | %d/%d, %d/%d; heading %.1f -> %.1f, dir %.1f -> %.1f\n", name, b.tried, b.accepted, b.right, b.wrong, b.wrong_raw, b.within_2sd,
              deg(b.worst_delta), deg(b.worst_alpha), b.with_dir, b.pull_right, b.pull_wrong, b.dir_pull_right, b.dir_pull_wrong,
              b.accepted ? deg(b.odo_err_delta_sum) / b.accepted : 0.0, b.accepted ? deg(b.match_err_delta_sum) / b.accepted : 0.0,
              b.with_dir ? deg(b.odo_err_alpha_sum) / b.with_dir : 0.0, b.with_dir ? deg(b.match_err_alpha_sum) / b.with_dir : 0.0);
}

struct PairRow {
  int i = 0, j = 0;
  lm::PairJudgement jd;
  double true_base = 0, odo_base = 0, true_dh_deg = 0, view_diff = 0, odo_pos_err = 0;
  bool heading_known = false;
  PairMatch pm;
};

}  // namespace

int main(int argc, char** argv) {
  std::vector<std::string> dirs;
  std::string conf_path, out_dir = ".", what = "truth,triangle";
  int threads = 4;
  bool pose_fix_on = false, all_pairs = false, odo_gate = true;
  lm::TruthRule rule;
  rule.max_path_m = 1.0;   // the rule used for the tables (docs/2026-12-10-landmark-matching-real.md): within 1 m of path of a sighting, or between two sightings
  rule.interp_gap_m = 4.0; // at most 4 m of path apart
  double rate = 3.0;
  double place_floor = StationMatchParams().odo_place_floor_m;
  double leg_rad_per_leg = CorrectorConfig().odo_rad_per_leg, leg_rad_per_rad = CorrectorConfig().odo_rad_per_rad;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const auto val = [&]() -> const char* { return i + 1 < argc ? argv[++i] : ""; };
    if (a == "--conf") conf_path = val();
    else if (a == "--out") out_dir = val();
    else if (a == "--what") what = val();
    else if (a == "--threads") threads = std::max(1, std::min(4, std::atoi(val())));
    else if (a == "--max-path") rule.max_path_m = std::atof(val());
    else if (a == "--pose-fix") pose_fix_on = std::string(val()) == "on";
    else if (a == "--rate") rate = std::atof(val());
    else if (a == "--all-pairs") all_pairs = true;
    else if (a == "--no-odo-gate") odo_gate = false;  // the matcher without its odometry gate (station_match.hpp odometry_disagrees): the table before it
    else if (a == "--odo-place-floor") place_floor = std::atof(val());  // the gate's place floor (station_match.hpp odo_place_floor_m), to try another
    else if (a == "--interp") rule.interp_gap_m = std::atof(val());
    else if (a == "--leg-rad-per-leg") leg_rad_per_leg = std::atof(val());  // what a leg's heading costs the graph (corrector.hpp), to try another
    else if (a == "--leg-rad-per-rad") leg_rad_per_rad = std::atof(val());
    else if (!a.empty() && a[0] != '-') dirs.push_back(a);
    else {
      std::fputs("usage: slam-landmarks DIR [DIR ...] [--conf FILE] [--what truth,triangle] [--out DIR] [--threads N<=4] [--max-path M] [--pose-fix on] [--no-odo-gate] [--odo-place-floor M] [--leg-rad-per-leg R] [--leg-rad-per-rad R]\n", stderr);
      return 2;
    }
  }
  if (dirs.empty()) {
    std::fputs("slam-landmarks: the recordings of one map, in order\n", stderr);
    return 2;
  }
  if (!conf_path.empty()) setenv("ROVER_CONF", conf_path.c_str(), 1);
  rover_conf::Conf conf = conf_path.empty() ? rover_conf::defaults() : rover_conf::read("slam-landmarks");
  std::fprintf(stderr, "slam-landmarks: mount: %s\n", rover::slam::apply_recording_mount(&conf, dirs[0]).c_str());  // the first recording's own (an old one: the old mast's)
  const CoreConfig core = core_config_from(conf);
  const int pan_tau_ms = std::stoi(conf.at("slam_pan_tau_ms"));
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  TjDecoder tj;
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
  LibjpegDecoder lj;
#endif
  GreyDecoder* dec = nullptr;
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  dec = tj.ok() ? &tj : nullptr;
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
  if (dec == nullptr) dec = &lj;
#endif
  if (dec == nullptr) {
    std::fputs("slam-landmarks: no JPEG decoder in this build\n", stderr);
    return 1;
  }
  const bool do_truth = what.find("truth") != std::string::npos, do_tri = what.find("triangle") != std::string::npos;
  const MapConfig mapc = map_config_from(core);
  CorrectorConfig cc;
  cc.match.odo_gate = odo_gate;
  cc.match.odo_place_floor_m = place_floor;
  cc.odo_rad_per_leg = leg_rad_per_leg;
  cc.odo_rad_per_rad = leg_rad_per_rad;
  corrector_config_from(core, mapc, pan_tau_ms, &cc);
  const double head_ahead = mapc.head_ahead_m;

  // ---- the home finds (the detector on every run) and the sightings (the fixer in shadow: every agreeing cluster, in the filter's own frame) ----
  std::vector<std::vector<HomeObs>> runs(dirs.size());
  std::vector<HomeSimResult> shadow(dirs.size());
  {
    const auto t0 = Clock::now();
    for (std::size_t k = 0; k < dirs.size(); ++k) {
      const HomeCollectSummary s = home_collect(dirs[k], dec, core, rate, HomeMarkerParams(), &runs[k]);
      if (!s.ok) {
        std::fprintf(stderr, "slam-landmarks: %s: %s\n", dirs[k].c_str(), s.error.c_str());
        return 1;
      }
    }
    HomeFixConfig hc;
    hc.act = false;
    HomeShift carry;
    double carry_var = 0;
    for (std::size_t k = 0; k < dirs.size(); ++k) home_simulate(runs[k], hc, &carry, &carry_var, &shadow[k]);
    std::printf("home finds: %.0f s\n", ms_since(t0) / 1000.0);
  }
  Timeline tl;
  {
    double path = 0;
    for (std::size_t k = 0; k < runs.size(); ++k)
      for (const HomeObs& o : runs[k]) {
        if (!tl.t.empty()) path += std::hypot(o.x - tl.x.back(), o.y - tl.y.back());
        tl.t.push_back(o.t_ns);
        tl.x.push_back(o.x);
        tl.y.push_back(o.y);
        tl.h.push_back(o.h);
        tl.path.push_back(path);
        tl.run.push_back(static_cast<int>(k));
      }
  }
  std::vector<lm::Sighting> sightings;
  {
    lm::Sighting s0;  // the rover was set on the marker
    s0.start = true;
    s0.t_ns = tl.t.front();
    s0.sigma_m = 0.05;
    sightings.push_back(s0);
    for (std::size_t k = 0; k < runs.size(); ++k)
      for (const HomeFixRow& f : shadow[k].fixes) {
        const std::size_t idx = tl.at(f.t_ns);
        lm::Sighting s;
        s.t_ns = f.t_ns;
        s.path_m = tl.path[idx];
        s.turn = f.dturn;
        s.heading = f.heading;
        const double px = tl.x[idx], py = tl.y[idx];
        const double c = std::cos(s.turn), sn = std::sin(s.turn);
        s.tx = px + f.dx - (c * px - sn * py);
        s.ty = py + f.dy - (sn * px + c * py);
        s.sigma_m = f.sigma_m;
        s.sigma_turn = f.sigma_turn;
        s.run = static_cast<int>(k);
        sightings.push_back(s);
      }
  }
  std::printf("sightings: %zu (the start, and %zu agreeing clusters of the triangle, %d with the point read)\n", sightings.size(), sightings.size() - 1,
              static_cast<int>(std::count_if(sightings.begin(), sightings.end(), [](const lm::Sighting& s) { return s.heading; })));

  // ---- the stations ----
  Collected col;
  StationMatchParams& mp = cc.match;
  if (!collect_all(dirs, dec, core, pan_tau_ms, mp, &col)) return 1;
  const std::size_t N = col.st.size();
  std::printf("stations: %zu, keyframes %zu (%.1f s of work here, ORB %.1f ms a keyframe)\n", N, col.keyframes, col.seconds, col.keyframes ? col.orb_ms_total / static_cast<double>(col.keyframes) : 0.0);
  {
    std::vector<int> per(dirs.size(), 0);
    for (int r : col.run) ++per[static_cast<std::size_t>(r)];
    std::printf("stations per run:");
    for (int c : per) std::printf(" %d", c);
    std::printf("\n");
  }

  std::vector<lm::StationTruth> truth(N);
  std::vector<double> spath(N);
  std::vector<lm::Se2> raw(N);
  for (std::size_t s = 0; s < N; ++s) {
    const Station& st = col.st[s].station;
    const std::size_t idx = tl.at(st.t_stop_ns);
    spath[s] = tl.path[idx];
    raw[s] = {st.x, st.y, st.heading};
    truth[s] = lm::truth_for(sightings, spath[s], raw[s], rule);
  }
  {
    int have = 0, hk = 0;
    for (const auto& t : truth) {
      have += t.have ? 1 : 0;
      hk += t.have && t.heading_known ? 1 : 0;
    }
    std::printf("stations with a truth (within %.2f m of path of a sighting): %d of %zu, %d with a heading read\n", rule.max_path_m, have, N, hk);
  }
  std::FILE* sf = std::fopen((out_dir + "/stations.csv").c_str(), "w");
  if (sf != nullptr) {
    std::fputs("station,run,t_stop_s,t_end_s,keyframes,odo_x,odo_y,odo_h_deg,sd_x_mm,path_m,truth,true_x,true_y,true_h_deg,heading_known,sd_m,d_path_m\n", sf);
    for (std::size_t s = 0; s < N; ++s) {
      const Station& st = col.st[s].station;
      const double t0 = static_cast<double>(tl.t.front());
      std::fprintf(sf, "%u,%d,%.2f,%.2f,%zu,%.4f,%.4f,%.2f,%.1f,%.3f,%d,%.4f,%.4f,%.2f,%d,%.3f,%.3f\n", st.id, col.run[s] + 1, (static_cast<double>(st.t_stop_ns) - t0) * 1e-9,
                   (static_cast<double>(st.t_end_ns) - t0) * 1e-9, col.st[s].rec.kf.size(), st.x, st.y, deg(st.heading), std::sqrt(st.cov[0]) * 1e3, spath[s], truth[s].have ? 1 : 0,
                   truth[s].pose.x, truth[s].pose.y, deg(truth[s].pose.h), truth[s].heading_known ? 1 : 0, truth[s].sd_m, truth[s].d_path_m);
    }
    std::fclose(sf);
  }

  // ================= truth =================
  if (do_truth) {
    const auto t0 = Clock::now();
    std::vector<std::pair<int, int>> pairs;
    for (std::size_t i = 0; i < N; ++i)
      for (std::size_t j = i + 1; j < N; ++j)
        if (all_pairs || (truth[i].have && truth[j].have)) pairs.emplace_back(static_cast<int>(i), static_cast<int>(j));
    std::vector<PairRow> rows(pairs.size());
    std::atomic<std::size_t> next{0};
    auto worker = [&]() {
      MatchScratch scratch;
      for (;;) {
        const std::size_t k = next.fetch_add(1);
        if (k >= pairs.size()) return;
        const int i = pairs[k].first, j = pairs[k].second;
        const lm::Se2 odo_rel = lm::between_se2(raw[static_cast<std::size_t>(i)], raw[static_cast<std::size_t>(j)]);
        PairRow& r = rows[k];
        r.i = i;
        r.j = j;
        r.pm = match_pair(col.st[static_cast<std::size_t>(i)].rec, col.st[static_cast<std::size_t>(j)].rec, cc.match, &scratch, true, odo_rel.h, odo_rel.x, odo_rel.y);
      }
    };
    std::vector<std::thread> th;
    for (int t = 0; t < threads; ++t) th.emplace_back(worker);
    for (std::thread& t : th) t.join();
    // judge
    lm::Bin by_base[4], by_view[4], all, big;  // big: 0.3 to 1.5 m (the issue's bar)
    lm::Bin base_view[4][4];
    std::map<std::string, int> why_all, why_bar;
    std::vector<double> bar_z_h, bar_z_d;
    int n_bar_acc_inflated = 0;
    std::FILE* pf = std::fopen((out_dir + "/pairs.csv").c_str(), "w");
    if (pf != nullptr)
      std::fputs("i,j,run_i,run_j,true_base_m,odo_base_m,true_dh_deg,odo_dh_deg,odo_pos_err_m,view_diff_deg,heading_known,ok,why,raw,unique,matches,inliers,cells,az_span,translation,heading_only,rotation_only,"
                 "delta_deg,sd_delta_deg,alpha_deg,sd_alpha_deg,err_delta_deg,err_alpha_deg,true_alpha_deg,odo_alpha_deg,wrong\n",
                 pf);
    int untruthed = 0, untruthed_acc = 0, untruthed_acc_cross = 0;
    lm::Bin acc_dh_hist;  // (unused: the untruthed accepted pairs are listed below)
    (void)acc_dh_hist;
    std::vector<std::string> untruthed_lines;
    for (PairRow& r : rows) {
      const std::size_t i = static_cast<std::size_t>(r.i), j = static_cast<std::size_t>(r.j);
      if (!truth[i].have || !truth[j].have) {  // matched for the count only: no truth to judge it by
        ++untruthed;
        if (r.pm.ok) {
          ++untruthed_acc;
          if (col.run[i] != col.run[j]) ++untruthed_acc_cross;
          const lm::Se2 od = lm::between_se2(raw[i], raw[j]);
          char b[200];
          std::snprintf(b, sizeof b, "  %3u %3u  r%d r%d  odometry base %.2f  claimed heading change %.1f vs odometry's %.1f deg (sd %.1f)  %s", col.st[i].station.id, col.st[j].station.id, col.run[i] + 1,
                        col.run[j] + 1, std::hypot(od.x, od.y), deg(r.pm.tv.delta), deg(od.h), deg(r.pm.tv.sd_delta * cc.sigma_inflate),
                        r.pm.tv.heading_only || r.pm.tv.rotation_only ? "heading only" : "with direction");
          untruthed_lines.emplace_back(b);
        }
        continue;
      }
      const lm::Se2 tr = lm::between_se2(truth[i].pose, truth[j].pose);
      const lm::Se2 od = lm::between_se2(raw[i], raw[j]);
      const lm::RelClaim ct = lm::claim_of(tr, head_ahead), co = lm::claim_of(od, head_ahead);
      const PairMatch& pm = r.pm;
      const double sd_d = pm.tv.sd_delta * cc.sigma_inflate, sd_a = pm.tv.sd_alpha * cc.sigma_inflate;
      // the truth's own direction sd at this baseline: the two positions' sd over the baseline (and the heading of i, which the direction is in the frame of)
      r.jd = lm::judge(pm.ok, pm.tv.translation, pm.tv.heading_only, pm.tv.rotation_only, pm.tv.delta, sd_d, pm.tv.alpha, sd_a, ct, co, lm::truth_dir_sd(truth[i], truth[j], ct.baseline),
                       lm::truth_delta_sd(truth[i], truth[j]), lm::WrongRule());
      r.true_base = ct.baseline;
      r.odo_base = co.baseline;
      r.true_dh_deg = deg(ct.delta);
      r.odo_pos_err = std::hypot(od.x - tr.x, od.y - tr.y);
      r.heading_known = truth[i].heading_known && truth[j].heading_known;
      // view-angle difference: the smallest difference of the cameras' yaw over the keyframe pairs, at the true headings
      double vd = 1e9;
      for (const KeyframeFeat& ka : col.st[i].rec.kf)
        for (const KeyframeFeat& kb : col.st[j].rec.kf)
          vd = std::min(vd, std::fabs(lm::wrapa((truth[i].pose.h + core.pan_sign * ka.pan_rad) - (truth[j].pose.h + core.pan_sign * kb.pan_rad))));
      r.view_diff = vd > 1e8 ? 0 : vd;
      const int bb = lm::baseline_bin(r.true_base), vb = lm::view_bin(r.view_diff);
      by_base[bb].add(r.jd);
      by_view[vb].add(r.jd);
      base_view[bb][vb].add(r.jd);
      all.add(r.jd);
      const std::string why = pm.ok ? "accepted" : pm.why;
      ++why_all[why];
      if (r.true_base >= 0.3 && r.true_base < 1.5) {
        big.add(r.jd);
        ++why_bar[why];
        if (pm.ok) {
          bar_z_h.push_back(r.jd.err_delta / std::max(r.jd.sd_delta, 1e-9));
          if (r.jd.claims_dir) bar_z_d.push_back(r.jd.err_alpha / std::max(r.jd.sd_alpha, 1e-9));
          n_bar_acc_inflated += 0;
        }
      }
      if (pf != nullptr)
        std::fprintf(pf, "%u,%u,%d,%d,%.3f,%.3f,%.2f,%.2f,%.3f,%.1f,%d,%d,\"%s\",%d,%d,%d,%d,%d,%.1f,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d\n", col.st[i].station.id,
                     col.st[j].station.id, col.run[i] + 1, col.run[j] + 1, r.true_base, r.odo_base, r.true_dh_deg, deg(od.h), r.odo_pos_err, deg(r.view_diff), r.heading_known ? 1 : 0,
                     pm.ok ? 1 : 0, pm.ok ? "" : pm.why, pm.raw_matches, pm.unique_matches, pm.tv.n_matches, pm.tv.n_inliers, pm.inlier_cells, pm.tv.az_span_deg, pm.tv.translation ? 1 : 0,
                     pm.tv.heading_only ? 1 : 0, pm.tv.rotation_only ? 1 : 0, deg(pm.tv.delta), deg(sd_d), deg(pm.tv.alpha), deg(sd_a), deg(r.jd.err_delta), deg(r.jd.err_alpha),
                     deg(ct.alpha), deg(co.alpha), r.jd.wrong ? 1 : 0);
    }
    if (pf != nullptr) std::fclose(pf);
    std::printf("\n=== TRUTH TABLE: %zu pairs matched by the real matcher (%.0f s, %d threads), %d of them with a truth for both stations ===\n", rows.size(), ms_since(t0) / 1000.0, threads,
                static_cast<int>(rows.size()) - untruthed);
    if (untruthed > 0) {
      std::printf("pairs with no truth: %d matched, %d accepted (%d across runs):\n", untruthed, untruthed_acc, untruthed_acc_cross);
      for (const std::string& l : untruthed_lines) std::printf("%s\n", l.c_str());
    }
    std::printf("wrRaw = heading over 3 deg or a claimed direction over 20 deg off the truth; wrong = that AND over twice what the truth itself can say (its own sd); in2sd = heading within 2 claimed sd and direction within 2 sd (claimed, with the truth's own)\n");
    std::printf("by TRUE baseline between the stations:\n");
    print_bin_header();
    for (int b = 0; b < 4; ++b) print_bin(kBaseNames[b], by_base[b]);
    print_bin("all", all);
    std::printf("the issue's bar, baselines 0.3 to 1.5 m:\n");
    print_bin_header();
    print_bin("0.3-1.5 m", big);
    std::printf("by view-angle difference (smallest over the keyframe pairs, true headings):\n");
    print_bin_header();
    for (int b = 0; b < 4; ++b) print_bin(kViewNames[b], by_view[b]);
    std::printf("baseline x view difference (tried / accepted):\n  %-12s", "");
    for (int v = 0; v < 4; ++v) std::printf(" %-13s", kViewNames[v]);
    std::printf("\n");
    for (int b = 0; b < 4; ++b) {
      std::printf("  %-12s", kBaseNames[b]);
      for (int v = 0; v < 4; ++v) std::printf(" %5d / %-5d ", base_view[b][v].tried, base_view[b][v].accepted);
      std::printf("\n");
    }
    std::printf("verdicts of all pairs / of the pairs at 0.3 to 1.5 m:\n");
    {
      std::vector<std::pair<int, std::string>> v;
      for (const auto& kv : why_all) v.emplace_back(kv.second, kv.first);
      std::sort(v.rbegin(), v.rend());
      for (const auto& e : v) std::printf("  %6d  (%d at 0.3-1.5 m)  %s\n", e.first, why_bar.count(e.second) ? why_bar[e.second] : 0, e.second.c_str());
    }
    // how the refused pairs at real baselines look in their own numbers: matches, inliers, cells (median), split by whether the views overlap
    {
      std::printf("the refused pairs at 0.3 to 1.5 m, by view difference (median descriptor matches pooled / unique / TwoView matches / inliers / cells):\n");
      for (int vb = 0; vb < 4; ++vb) {
        std::vector<double> raw_m, uni, mat, inl, cel;
        for (const PairRow& r : rows) {
          if (r.pm.ok || r.true_base < 0.3 || r.true_base >= 1.5 || lm::view_bin(r.view_diff) != vb) continue;
          raw_m.push_back(r.pm.raw_matches);
          uni.push_back(r.pm.unique_matches);
          mat.push_back(r.pm.tv.n_matches);
          inl.push_back(r.pm.tv.n_inliers);
          cel.push_back(r.pm.inlier_cells);
        }
        std::printf("  view %-12s n %4zu: %.0f / %.0f / %.0f / %.0f / %.0f\n", kViewNames[vb], raw_m.size(), median_of(raw_m), median_of(uni), median_of(mat), median_of(inl), median_of(cel));
      }
    }
    {  // the views that overlap (under 15 degrees apart): what stops the pair as the baseline grows
      std::printf("pairs whose views overlap (under 15 deg apart), by baseline: median descriptor matches pooled / unique / TwoView matches / inliers / cells, and the verdicts:\n");
      for (int b = 0; b < 4; ++b) {
        std::vector<double> raw_m, uni, mat, inl, cel;
        std::map<std::string, int> why;
        int n = 0;
        for (const PairRow& r : rows) {
          if (lm::baseline_bin(r.true_base) != b || lm::view_bin(r.view_diff) != 0 || !truth[static_cast<std::size_t>(r.i)].have || !truth[static_cast<std::size_t>(r.j)].have) continue;
          ++n;
          raw_m.push_back(r.pm.raw_matches);
          uni.push_back(r.pm.unique_matches);
          mat.push_back(r.pm.tv.n_matches);
          inl.push_back(r.pm.tv.n_inliers);
          cel.push_back(r.pm.inlier_cells);
          ++why[r.pm.ok ? "accepted" : r.pm.why];
        }
        std::printf("  %-12s n %4d: %.0f / %.0f / %.0f / %.0f / %.0f ;", kBaseNames[b], n, median_of(raw_m), median_of(uni), median_of(mat), median_of(inl), median_of(cel));
        for (const auto& kv : why) std::printf(" %s %d;", kv.first.c_str(), kv.second);
        std::printf("\n");
      }
    }
    if (!bar_z_h.empty()) {
      std::sort(bar_z_h.begin(), bar_z_h.end());
      std::printf("accepted at 0.3-1.5 m: heading error / claimed sd: median %.2f, max %.2f", bar_z_h[bar_z_h.size() / 2], bar_z_h.back());
      if (!bar_z_d.empty()) {
        std::sort(bar_z_d.begin(), bar_z_d.end());
        std::printf("; direction: median %.2f, max %.2f", bar_z_d[bar_z_d.size() / 2], bar_z_d.back());
      }
      std::printf("\n");
    }
    (void)n_bar_acc_inflated;
    // the accepted pairs one by one (they are few)
    std::printf("the accepted pairs (station i, j; runs; true baseline m; odometry's position error of the pair m; view diff deg; heading err / claimed sd deg; direction err / sd deg; verdict):\n");
    for (const PairRow& r : rows) {
      if (!r.pm.ok || !truth[static_cast<std::size_t>(r.i)].have || !truth[static_cast<std::size_t>(r.j)].have) continue;
      std::printf("  %3u %3u  r%d r%d  base %.2f  odoerr %.2f  view %4.0f  hd %5.1f / %.1f  dir %s  %s%s\n", col.st[static_cast<std::size_t>(r.i)].station.id, col.st[static_cast<std::size_t>(r.j)].station.id,
                  col.run[static_cast<std::size_t>(r.i)] + 1, col.run[static_cast<std::size_t>(r.j)] + 1, r.true_base, r.odo_pos_err, deg(r.view_diff), deg(r.jd.err_delta), deg(r.jd.sd_delta),
                  r.jd.claims_dir ? (std::to_string(deg(r.jd.err_alpha)).substr(0, 5) + " / " + std::to_string(deg(r.jd.sd_alpha)).substr(0, 4)).c_str() : "none", r.jd.wrong ? "WRONG" : "ok",
                  r.heading_known ? "" : " (truth heading from odometry)");
    }
  }

  // ================= triangle =================
  if (do_tri) {
    for (int variant = 0; variant < (pose_fix_on ? 2 : 1); ++variant) {
      CorrectorConfig c2 = cc;
      c2.fix.enabled = variant == 1;
      c2.fix.act = variant == 1;
      Corrector corr(c2);
      struct Ev {
        std::int64_t t_end;
        Pose2 c;
      };
      std::vector<Ev> evs;
      std::vector<double> cost_ms;
      std::uint64_t cands = 0, matched = 0, refused = 0, edges = 0, rejected = 0, agree_ref = 0, solved = 0, fixes = 0;
      std::vector<lm::Se2> mapped;
      std::vector<std::vector<PairLog>> logs;
      for (std::size_t s = 0; s < N; ++s) {
        const Station& st = col.st[s].station;
        StationRec rec = col.st[s].rec;
        double leg[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
        if (s > 0) {
          const Station& a = col.st[s - 1].station;
          const double c = std::cos(a.heading), sn = std::sin(a.heading);
          const double R[3][3] = {{c, sn, 0}, {-sn, c, 0}, {0, 0, 1}};
          double d[3][3], t[3][3], o[3][3];
          for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) d[i][j] = st.cov[i * 3 + j] - a.cov[i * 3 + j];
          for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) {
              t[i][j] = 0;
              for (int k = 0; k < 3; ++k) t[i][j] += R[i][k] * d[k][j];
            }
          for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) {
              o[i][j] = 0;
              for (int k = 0; k < 3; ++k) o[i][j] += t[i][k] * R[j][k];
            }
          for (std::size_t i = 0; i < 3; ++i) leg[i * 4] = std::max(o[i][i], 0.0);
        }
        const auto t0 = Clock::now();
        const CorrectionReport rep = corr.add_station(std::move(rec), Pose2{st.x, st.y, st.heading}, s > 0 ? leg : nullptr);
        cost_ms.push_back(ms_since(t0));
        evs.push_back({st.t_end_ns, corr.correction()});
        cands += static_cast<std::uint64_t>(rep.candidates);
        matched += static_cast<std::uint64_t>(rep.matched);
        refused += static_cast<std::uint64_t>(rep.refused);
        edges += static_cast<std::uint64_t>(rep.edges_added);
        rejected += static_cast<std::uint64_t>(rep.edges_rejected);
        agree_ref += static_cast<std::uint64_t>(rep.agree_refused);
        solved += rep.solved ? 1 : 0;
        fixes += rep.have_fix ? 1 : 0;
        logs.push_back(rep.pairs);
      }
      // the triangle: each sharp find's place, through the correction in force at its time
      std::printf("\n=== TRIANGLE TABLE, corrections ON%s, the home fix never seen (the triangle is the judge) ===\n", variant == 1 ? " with pose fixes" : "");
      std::printf("corrector: %zu stations, %llu candidate pairs, %llu matched (accepted), %llu refused, %llu refused as repeated structure, %llu edges added, %llu rejected by the graph, %llu solves, %llu pose fixes\n", N,
                  static_cast<unsigned long long>(cands), static_cast<unsigned long long>(matched), static_cast<unsigned long long>(refused), static_cast<unsigned long long>(agree_ref),
                  static_cast<unsigned long long>(edges), static_cast<unsigned long long>(rejected), static_cast<unsigned long long>(solved), static_cast<unsigned long long>(fixes));
      std::printf("cost of Corrector::add_station on this machine: mean %.1f ms, median %.1f, max %.1f (a station, 5 keyframes of up to 500 ORB features; Pi 4 at 5x: mean %.0f ms, max %.0f ms)\n",
                  std::accumulate(cost_ms.begin(), cost_ms.end(), 0.0) / static_cast<double>(cost_ms.size()), median_of(cost_ms), *std::max_element(cost_ms.begin(), cost_ms.end()),
                  5.0 * std::accumulate(cost_ms.begin(), cost_ms.end(), 0.0) / static_cast<double>(cost_ms.size()), 5.0 * *std::max_element(cost_ms.begin(), cost_ms.end()));
      auto c_at = [&](std::int64_t t) {
        Pose2 c;
        for (const Ev& e : evs) {
          if (e.t_end > t) break;
          c = e.c;
        }
        return c;
      };
      struct Find {
        std::int64_t t;
        int run;
        double ox, oy, fx, fy;  // raw pose x y h and the find in the rover's frame (via the cos/sin below)
        double h;
      };
      std::vector<Find> finds;
      for (std::size_t k = 0; k < runs.size(); ++k)
        for (const HomeFindRow& f : shadow[k].finds)
          if (f.sharp) finds.push_back({f.t_ns, static_cast<int>(k), f.pose_x, f.pose_y, f.fwd_m, f.left_m, f.pose_h});
      std::printf("%-4s %5s | %-24s | %-24s | %s\n", "run", "n", "without: mean / median / max |place| m", "with corrections: mean / median / max", "corrections in the run (stations that changed C: sizes m)");
      std::vector<std::vector<double>> without(runs.size()), with(runs.size());
      auto place = [&](const Find& f, const Pose2& c) {
        const Pose2 p = compose(c, Pose2{f.ox, f.oy, f.h});
        const double cx = std::cos(p.h), sx = std::sin(p.h);
        return std::hypot(p.x + cx * f.fx - sx * f.fy, p.y + sx * f.fx + cx * f.fy);
      };
      for (const Find& f : finds) {
        without[static_cast<std::size_t>(f.run)].push_back(place(f, Pose2()));
        with[static_cast<std::size_t>(f.run)].push_back(place(f, c_at(f.t)));
      }
      const auto mean = [](const std::vector<double>& v) {
        double s = 0;
        for (double x : v) s += x;
        return v.empty() ? 0.0 : s / static_cast<double>(v.size());
      };
      for (std::size_t k = 0; k < runs.size(); ++k) {
        std::string sizes;
        int changes = 0;
        Pose2 prev;
        for (std::size_t s = 0; s < N; ++s) {
          if (col.run[s] != static_cast<int>(k)) {
            prev = evs[s].c;
            continue;
          }
          const Pose2 c = evs[s].c;
          // the size of the change of C at the rover's pose then (how far the map frame moved the pose)
          const Pose2 p = compose(c, Pose2{raw[s].x, raw[s].y, raw[s].h}), q = compose(prev, Pose2{raw[s].x, raw[s].y, raw[s].h});
          const double mv = std::hypot(p.x - q.x, p.y - q.y);
          if (mv > 1e-4 || std::fabs(lm::wrapa(p.h - q.h)) > 1e-5) {
            ++changes;
            char b[32];
            std::snprintf(b, sizeof b, " %.2f", mv);
            sizes += b;
          }
          prev = c;
        }
        std::printf("%-4zu %5zu | %.3f / %.3f / %.3f      | %.3f / %.3f / %.3f      | %d: %s\n", k + 1, without[k].size(), mean(without[k]), median_of(without[k]),
                    without[k].empty() ? 0.0 : *std::max_element(without[k].begin(), without[k].end()), mean(with[k]), median_of(with[k]),
                    with[k].empty() ? 0.0 : *std::max_element(with[k].begin(), with[k].end()), changes, sizes.c_str());
      }
      // each correction, against the finds that followed it (until the next station): did the triangle get nearer or farther?
      int judged = 0, nearer = 0, farther = 0;
      double gain_sum = 0;
      std::printf("corrections that moved the pose, judged on the finds between this station and the next (|place| with the previous C -> with the new C):\n");
      for (std::size_t s = 1; s < N; ++s) {
        const Pose2 c0 = evs[s - 1].c, c1 = evs[s].c;
        const std::int64_t ta = evs[s].t_end, tb = s + 1 < N ? evs[s + 1].t_end : ta + 60000000000LL;
        const Pose2 p = compose(c1, Pose2{raw[s].x, raw[s].y, raw[s].h}), q = compose(c0, Pose2{raw[s].x, raw[s].y, raw[s].h});
        const double mv = std::hypot(p.x - q.x, p.y - q.y);
        if (mv < 0.02) continue;
        std::vector<double> a, b;
        for (const Find& f : finds)
          if (f.t >= ta && f.t < tb) {
            a.push_back(place(f, c0));
            b.push_back(place(f, c1));
          }
        if (a.empty()) {
          std::printf("  station %u (run %d): C moved the pose %.2f m; no sharp find before the next station\n", col.st[s].station.id, col.run[s] + 1, mv);
          continue;
        }
        ++judged;
        const bool near_ = mean(b) < mean(a);
        near_ ? ++nearer : ++farther;
        gain_sum += mean(a) - mean(b);
        std::printf("  station %u (run %d): C moved the pose %.2f m; %zu finds: %.2f -> %.2f m  %s\n", col.st[s].station.id, col.run[s] + 1, mv, a.size(), mean(a), mean(b), near_ ? "nearer" : "FARTHER");
      }
      std::printf("judged %d corrections: %d moved the triangle nearer, %d farther; summed change %.2f m\n", judged, nearer, farther, -gain_sum);
      // the pairs the corrector tried, judged against truth
      lm::Bin tried_bin[4], tried_all;
      std::printf("the pairs the corrector itself tried (candidates of its graph), with a truth for both stations:\n");
      for (std::size_t s = 0; s < logs.size(); ++s)
        for (const PairLog& p : logs[s]) {
          const std::size_t i = static_cast<std::size_t>(p.i);
          if (!truth[i].have || !truth[s].have) continue;
          const lm::Se2 tr = lm::between_se2(truth[i].pose, truth[s].pose);
          const lm::Se2 od = lm::between_se2(raw[i], raw[s]);
          const lm::RelClaim ct = lm::claim_of(tr, head_ahead), co = lm::claim_of(od, head_ahead);
          const lm::PairJudgement jd = lm::judge(p.ok, p.translation, p.heading_only, p.rotation_only, p.delta, p.sd_delta * c2.sigma_inflate, p.alpha, p.sd_alpha * c2.sigma_inflate, ct, co,
                                                 lm::truth_dir_sd(truth[i], truth[s], ct.baseline), lm::truth_delta_sd(truth[i], truth[s]), lm::WrongRule());
          tried_bin[lm::baseline_bin(ct.baseline)].add(jd);
          tried_all.add(jd);
        }
      print_bin_header();
      for (int b = 0; b < 4; ++b) print_bin(kBaseNames[b], tried_bin[b]);
      print_bin("all", tried_all);
    }
  }
  return 0;
}
