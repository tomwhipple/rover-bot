// slam-match: match the stations of recordings against each other, across recordings too (rover-bot#45). It replays each
// recording through the station detector and the keyframe choice exactly as roverslam does (replay.hpp, keyframe_collect.hpp),
// then runs the station matcher (station_match.hpp) over every pair of stations and prints what each pair gives: the matches,
// the inliers, the heading change and the direction with their sd, the sonar verdict. With --pictures DIR it writes, for the
// pairs asked for, a PNG with the two keyframes side by side and the inlier matches drawn. Nothing is written into the
// recordings; nothing is sent anywhere.
//
//   slam-match [--conf FILE] [--pictures DIR] [--picture-pairs N] [--bench] [--min-print N] REC_DIR...
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "map_feed.hpp"
#include "replay.hpp"
#include "station_feed.hpp"
#include "keyframe_collect.hpp"
#include "mount_calibration.hpp"
#include "orb_describer.hpp"
#include "map_files.hpp"
#include "match_truth.hpp"
#include "../vision/cv.hpp"
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
#include "tj_decoder.hpp"
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
#include "jpeg_decoder.hpp"
#endif

namespace {

using namespace rover::slam;

struct Named {
  std::string name;  // "floor-02#0"
  std::string rec;
  CollectedStation cs;
};

double deg(double r) { return r * 180.0 / 3.14159265358979323846; }

const char* kUsage =
    "usage: slam-match [--conf FILE] [--pictures DIR] [--picture-pairs N] [--bench] [--all] REC_DIR...\n"
    "  --pictures DIR       write side-by-side keyframe pictures with the inlier matches for the best N and the N most doubtful pairs\n"
    "  --picture-pairs N    how many of each (default 3)\n"
    "  --bench              time the matcher (screen, one pair, a station against 100) and compare with OpenCV's BFMatcher\n"
    "  --all                print every pair, not only those with some matches\n"
    "  --calibrate-mount    estimate the camera's pitch and roll from all the pairs (grid, RANSAC inliers), then match with them\n"
    "  --tilt-deg D, --roll-deg D   the mount's pitch (down positive) and roll to match with (default 0)\n"
    "  --att-pitch S, --att-roll S  use the IMU's body attitude at each keyframe, times S (+1 as measured, -1 reversed, 0 not used)\n"
    "  --truth CSV          the twin's truth log of the (single) recording: every pair's row also gets the true relative pose\n"
    "  --tsv FILE           write one row per station pair (all of them) to FILE, with the truth columns when --truth is given;\n"
    "                       FILE.kf gets one row per keyframe with its pan against the true pan (needs --truth)\n"
    "  --label TEXT         the run's name in the first column of the rows (default: the recording's)\n";

bool draw_pair(GreyDecoder* dec, const Named& A, const Named& B, const PairMatch& pm, const std::string& path, bool inliers_only) {
  // the keyframe pair with the most inliers
  int best = -1, bi = -1;
  for (std::size_t i = 0; i < pm.used.size(); ++i)
    if (pm.used[i].inliers > bi) {
      bi = pm.used[i].inliers;
      best = static_cast<int>(i);
    }
  if (best < 0) {
    // no inliers at all: the pair with the most matches
    for (std::size_t i = 0; i < pm.used.size(); ++i)
      if (pm.used[i].matches > bi) {
        bi = pm.used[i].matches;
        best = static_cast<int>(i);
      }
  }
  if (best < 0) return false;
  const PairMatch::Used& u = pm.used[static_cast<std::size_t>(best)];
  std::vector<unsigned char> ga(1280 * 960), gb(1280 * 960);
  int wa = 0, ha = 0, wb = 0, hb = 0;
  const auto& ja = A.cs.jpeg[static_cast<std::size_t>(u.ka)];
  const auto& jb = B.cs.jpeg[static_cast<std::size_t>(u.kb)];
  if (!dec->decode_full_grey(ja.data(), ja.size(), ga.data(), ga.size(), &wa, &ha)) return false;
  if (!dec->decode_full_grey(jb.data(), jb.size(), gb.data(), gb.size(), &wb, &hb)) return false;
  const int W = wa + wb + 8, H = std::max(ha, hb);
  cv::Mat img(H, W, CV_8UC3, cv::Scalar(30, 30, 30));
  for (int y = 0; y < ha; ++y)
    for (int x = 0; x < wa; ++x) {
      const unsigned char g = ga[static_cast<std::size_t>(y) * static_cast<std::size_t>(wa) + static_cast<std::size_t>(x)];
      img.at<cv::Vec3b>(y, x) = cv::Vec3b(g, g, g);
    }
  for (int y = 0; y < hb; ++y)
    for (int x = 0; x < wb; ++x) {
      const unsigned char g = gb[static_cast<std::size_t>(y) * static_cast<std::size_t>(wb) + static_cast<std::size_t>(x)];
      img.at<cv::Vec3b>(y, wa + 8 + x) = cv::Vec3b(g, g, g);
    }
  const KeyframeFeat& ka = A.cs.rec.kf[static_cast<std::size_t>(u.ka)];
  const KeyframeFeat& kb = B.cs.rec.kf[static_cast<std::size_t>(u.kb)];
  int drawn_in = 0, drawn_out = 0;
  for (std::size_t i = 0; i < pm.origin.size(); ++i) {
    const PairMatch::Origin& o = pm.origin[i];
    if (o.ka != u.ka || o.kb != u.kb) continue;
    const bool in = i < pm.tv.inlier.size() && pm.tv.inlier[i];
    if (!in && (inliers_only || drawn_out >= 40)) continue;
    const KeyPointRec& pa = ka.pts[static_cast<std::size_t>(o.ia)];
    const KeyPointRec& pb = kb.pts[static_cast<std::size_t>(o.ib)];
    const cv::Point p1(static_cast<int>(pa.x), static_cast<int>(pa.y)), p2(wa + 8 + static_cast<int>(pb.x), static_cast<int>(pb.y));
    const cv::Scalar col = in ? cv::Scalar(60, 230, 60) : cv::Scalar(40, 40, 230);
    cv::line(img, p1, p2, col, 1);
    cv::circle(img, p1, 3, col, 1);
    cv::circle(img, p2, 3, col, 1);
    (in ? drawn_in : drawn_out)++;
  }
  std::fprintf(stderr, "  picture %s: keyframes %d/%d, %d inlier lines, %d other\n", path.c_str(), u.ka, u.kb, drawn_in, drawn_out);
  return write_png(path, W, H, 3, [&] {
    static std::vector<unsigned char> rgb;
    rgb.assign(static_cast<std::size_t>(W) * static_cast<std::size_t>(H) * 3, 0);
    for (int y = 0; y < H; ++y)
      for (int x = 0; x < W; ++x) {
        const cv::Vec3b v = img.at<cv::Vec3b>(y, x);  // B, G, R
        unsigned char* d = &rgb[(static_cast<std::size_t>(y) * static_cast<std::size_t>(W) + static_cast<std::size_t>(x)) * 3];
        d[0] = v[2];
        d[1] = v[1];
        d[2] = v[0];
      }
    return rgb.data();
  }());
}

}  // namespace

int main(int argc, char** argv) {
  std::vector<std::string> recs;
  std::string conf_path, pic_dir;
  int pic_n = 3;
  bool bench = false, all = false;
  double tilt_deg = 0, roll_deg = 0, focal = 632.0;
  bool calibrate = false;
  double att_pitch = 0, att_roll = 0;
  std::string truth_path, tsv_path, label;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--truth" && i + 1 < argc) {
      truth_path = argv[++i];
      continue;
    }
    if (a == "--tsv" && i + 1 < argc) {
      tsv_path = argv[++i];
      continue;
    }
    if (a == "--label" && i + 1 < argc) {
      label = argv[++i];
      continue;
    }
    if (a == "--conf" && i + 1 < argc) conf_path = argv[++i];
    else if (a == "--pictures" && i + 1 < argc) pic_dir = argv[++i];
    else if (a == "--picture-pairs" && i + 1 < argc) pic_n = std::atoi(argv[++i]);
    else if (a == "--bench") bench = true;
    else if (a == "--all") all = true;
    else if (a == "--tilt-deg" && i + 1 < argc) tilt_deg = std::atof(argv[++i]);
    else if (a == "--roll-deg" && i + 1 < argc) roll_deg = std::atof(argv[++i]);
    else if (a == "--calibrate-mount") calibrate = true;
    else if (a == "--att-pitch" && i + 1 < argc) att_pitch = std::atof(argv[++i]);
    else if (a == "--att-roll" && i + 1 < argc) att_roll = std::atof(argv[++i]);
    else if (a == "--focal" && i + 1 < argc) focal = std::atof(argv[++i]);
    else if (!a.empty() && a[0] != '-') recs.push_back(a);
    else {
      std::fputs(kUsage, stderr);
      return 2;
    }
  }
  if (recs.empty()) {
    std::fputs(kUsage, stderr);
    return 2;
  }
  if (!conf_path.empty()) setenv("ROVER_CONF", conf_path.c_str(), 1);
  rover_conf::Conf conf = rover_conf::read("slam-match");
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
    std::fputs("slam-match: no JPEG decoder in this build\n", stderr);
    return 1;
  }
  StationMatchParams mp;
  mp.cam.tilt_rad = tilt_deg * 3.14159265358979323846 / 180.0;
  mp.cam.roll_rad = roll_deg * 3.14159265358979323846 / 180.0;
  mp.cam.f = focal;
  mp.att_pitch_scale = att_pitch;
  mp.att_roll_scale = att_roll;
  std::vector<Named> all_st;
  for (const std::string& dir : recs) {
    ReplayOptions opt;
    opt.core = core_config_from(conf);
    opt.threads = std::stoi(conf.at("slam_cv_threads"));
    opt.decoder = dec;
    StationConfig sc;
    sc.pan_sign = opt.core.pan_sign;
    std::unique_ptr<KeyframeDescriber> describer = make_orb_describer(500);
    KeyframeRule rule;
    rule.pan_lag_ns = map_config_from(opt.core).pan_lag_ns;
    KeyframeCollector collector(dec, describer.get(), rule, mp);
    TeeSink tee(nullptr, nullptr);
    StationFeed feed(sc, &tee, nullptr);
    feed.set_listener(&collector);
    auto attitude = std::make_unique<AttitudeTrack>();
    collector.set_attitude(attitude.get());
    opt.attitude = attitude.get();
    opt.state_tap = &feed;
    opt.frame_tap = &collector;
    const ReplayResult r = replay_recording(dir, opt, &feed);
    feed.finish();
    if (!r.ok) {
      std::fprintf(stderr, "slam-match: %s: %s\n", dir.c_str(), r.error.c_str());
      return 1;
    }
    std::string base = dir;
    while (!base.empty() && base.back() == '/') base.pop_back();
    const std::size_t sl = base.find_last_of('/');
    if (sl != std::string::npos) base = base.substr(sl + 1);
    for (CollectedStation& cs : collector.stations()) {
      Named n;
      n.rec = base;
      n.name = base + "#" + std::to_string(cs.station.id);
      n.cs = std::move(cs);
      all_st.push_back(std::move(n));
    }
  }
  std::printf("stations: %zu\n", all_st.size());
  for (const Named& n : all_st) {
    std::size_t feats = 0;
    for (const KeyframeFeat& k : n.cs.rec.kf) feats += k.pts.size();
    for (std::size_t k = 0; k < n.cs.rec.kf.size(); ++k) {
      const KeyframeFeat& kf = n.cs.rec.kf[k];
      std::printf("  %-22s keyframe %zu pan %+.0f attitude %s pitch %+.2f roll %+.2f deg\n", n.name.c_str(), k, deg(kf.pan_rad), kf.att_valid ? "ok" : "none",
                  deg(kf.att_pitch_rad), deg(kf.att_roll_rad));
    }
    std::printf("  %-22s keyframes %zu, features %zu, sweep readings %zu, pose (%.2f, %.2f, %.1f deg), boot s stop %.3f end %.3f\n", n.name.c_str(),
                n.cs.rec.kf.size(), feats, n.cs.rec.sweep.size(), n.cs.rec.x, n.cs.rec.y, deg(n.cs.rec.heading),
                static_cast<double>(n.cs.station.t_stop_ns) / 1e9, static_cast<double>(n.cs.station.t_end_ns) / 1e9);
  }

  MatchScratch sc;
  if (calibrate) {
    // The mount's pitch and roll from every pair's pooled matches (the pooling does not depend on the mount).
    std::vector<std::vector<PixelMatch>> pools;
    std::vector<std::pair<std::size_t, std::size_t>> who;
    for (std::size_t i = 0; i < all_st.size(); ++i)
      for (std::size_t j = i + 1; j < all_st.size(); ++j) {
        PairMatch pm = match_pair(all_st[i].cs.rec, all_st[j].cs.rec, mp, &sc, false, 0, 0, 0);
        pools.push_back(std::move(pm.pix));
        who.emplace_back(i, j);
      }
    const auto t0 = std::chrono::steady_clock::now();
    const MountEstimate me = estimate_mount(pools, mp);
    std::printf("\nmount calibration over %d pairs (%.1f s): pitch %.1f deg (sd %.1f), roll %.1f deg (sd %.1f); score %d at the best cell, %d at (0, 0)\n", me.pairs,
                std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), me.pitch_deg, me.pitch_sd_deg, me.roll_deg, me.roll_sd_deg, me.score_best,
                me.score_zero);
    for (const MountEstimate::PerPair& pp : me.per_pair) {
      if (pp.index < 0 || static_cast<std::size_t>(pp.index) >= who.size()) continue;
      std::printf("  %-22s %-22s matches %3d: best (pitch %+.0f, roll %+.0f) %3d inliers, at (0, 0) %3d\n", all_st[who[static_cast<std::size_t>(pp.index)].first].name.c_str(),
                  all_st[who[static_cast<std::size_t>(pp.index)].second].name.c_str(), pp.n_matches, pp.pitch_deg, pp.roll_deg, pp.best, pp.at_zero);
    }
    std::printf("  profile along pitch at roll %.0f:", me.roll_deg);
    for (std::size_t k = 0; k < me.profile_score.size(); ++k) std::printf(" %+.0f:%d", me.profile_pitch_deg[k], me.profile_score[k]);
    std::printf("\n");
    if (me.ok) {
      mp.cam.tilt_rad = me.pitch_deg * 3.14159265358979323846 / 180.0;
      mp.cam.roll_rad = me.roll_deg * 3.14159265358979323846 / 180.0;
    }
  }
  struct Row {
    std::size_t i = 0, j = 0;
    PairMatch pm;
    double ms = 0;
  };
  std::vector<Row> rows;
  twin::TruthLog truth;
  const bool have_truth = !truth_path.empty() && truth.load(truth_path);
  if (!truth_path.empty() && !have_truth) {
    std::fprintf(stderr, "slam-match: cannot read the truth log %s\n", truth_path.c_str());
    return 1;
  }
  std::FILE* tsv = nullptr;
  std::FILE* kftsv = nullptr;
  std::vector<twin::TruthRow> st_truth(all_st.size());
  if (have_truth)
    for (std::size_t i = 0; i < all_st.size(); ++i)  // the body is at rest from t_stop to t_end: the middle
      st_truth[i] = truth.at(all_st[i].cs.station.t_stop_ns + (all_st[i].cs.station.t_end_ns - all_st[i].cs.station.t_stop_ns) / 2);
  if (!tsv_path.empty()) {
    tsv = std::fopen(tsv_path.c_str(), "w");
    if (tsv == nullptr) {
      std::fprintf(stderr, "slam-match: cannot write %s\n", tsv_path.c_str());
      return 1;
    }
    std::fputs("run\tA\tB\ttrue_delta\ttrue_alpha\ttrue_len\ttrue_dx\ttrue_dy\todo_delta\todo_dx\todo_dy\tverdict\twhy\test_delta\tsd_delta\test_alpha\tsd_alpha\t"
               "err_delta\terr_delta_sd\terr_alpha\terr_alpha_sd\traw\tunique\tinliers\taz_span\trot_fraction\tsecond_inl\t"
               "sonar_conclusive\tsonar_viol\tsonar_violated\tsonar_judged\tsonar_len\tsonar_peak\tsonar_supported\n",
               tsv);
    if (have_truth) {
      kftsv = std::fopen((tsv_path + ".kf").c_str(), "w");
      if (kftsv != nullptr) std::fputs("run\tstation\tkf\tt_s\tstamped_pan\ttrue_pan\terr_pan\n", kftsv);
    }
  }
  if (kftsv != nullptr) {
    for (std::size_t i = 0; i < all_st.size(); ++i) {
      const CollectedStation& cs = all_st[i].cs;
      for (std::size_t k = 0; k < cs.t_ns.size(); ++k) {
        const double tp = truth.at(cs.t_ns[k]).pan_deg;
        std::fprintf(kftsv, "%s\t%s\t%zu\t%.3f\t%.2f\t%.2f\t%.2f\n", label.empty() ? all_st[i].rec.c_str() : label.c_str(), all_st[i].name.c_str(), k,
                     static_cast<double>(cs.t_ns[k]) / 1e9, cs.pan_deg[k], tp, cs.pan_deg[k] - tp);
      }
    }
    std::fclose(kftsv);
  }
  std::printf("\n%-22s %-22s %6s %6s %5s  %-28s %-26s %-22s %s\n", "A", "B", "raw", "inl", "span", "delta B-A deg (sd)", "direction deg (sd)", "sonar", "verdict");
  for (std::size_t i = 0; i < all_st.size(); ++i) {
    for (std::size_t j = i + 1; j < all_st.size(); ++j) {
      Row r;
      r.i = i;
      r.j = j;
      const Named& A = all_st[i];
      const Named& B = all_st[j];
      const bool same = A.rec == B.rec;
      double odo_delta = 0, odx = 0, ody = 0;
      if (same) {  // the two stations share a frame: the estimate's placement of B in A's frame
        odo_delta = B.cs.rec.heading - A.cs.rec.heading;
        const double c = std::cos(-A.cs.rec.heading), s = std::sin(-A.cs.rec.heading);
        const double dx = B.cs.rec.x - A.cs.rec.x, dy = B.cs.rec.y - A.cs.rec.y;
        odx = c * dx - s * dy;
        ody = s * dx + c * dy;
      }
      const auto t0 = std::chrono::steady_clock::now();
      r.pm = match_pair(A.cs.rec, B.cs.rec, mp, &sc, same, odo_delta, odx, ody);
      r.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      const PairMatch& pm = r.pm;
      if (all || pm.raw_matches >= 12) {
        char d[40] = "-", a[40] = "-", so[72] = "-";
        if (pm.tv.n_inliers > 0) {
          std::snprintf(d, sizeof d, "%+.1f (%.1f)", deg(pm.tv.delta), deg(pm.tv.sd_delta));
          if (pm.tv.translation) std::snprintf(a, sizeof a, "%+.0f (%.0f)", deg(pm.tv.alpha), deg(pm.tv.sd_alpha));
          else std::snprintf(a, sizeof a, "not claimed");
        }
        if (pm.sweep.conclusive) std::snprintf(so, sizeof so, "viol %.2f (%d/%d) L %.2f pk %.0f rot %.2f", pm.sweep.violation, pm.sweep.violated, pm.sweep.judged_at_best, pm.sweep.lambda, pm.sweep.peak_margin, pm.tv.rot_fraction);
        else std::snprintf(so, sizeof so, "inconclusive");
        char alt[60] = "";
        if (pm.tv.second_inliers > 0) std::snprintf(alt, sizeof alt, " [2nd motion (%+.0f, %+.0f) %d inl; 1st (%+.0f, %+.0f)]", deg(pm.tv.second_delta), deg(pm.tv.second_alpha), pm.tv.second_inliers, deg(pm.tv.delta), deg(pm.tv.alpha));
        std::printf("%-22s %-22s %6d %6d %5.0f  %-28s %-26s %-22s %s%s%s%s [%.0f ms]\n", A.name.c_str(), B.name.c_str(), pm.raw_matches, pm.tv.n_inliers,
                    pm.tv.az_span_deg, d, a, so, pm.ok ? "ACCEPT" : "refuse", pm.ok ? "" : ": ", pm.ok ? "" : pm.why, alt, r.ms);
      }
      if (tsv != nullptr) {
        const double nan = std::nan("");
        twin::TruePair tp;
        if (have_truth) tp = twin::true_pair(st_truth[i], st_truth[j], mp.sweep.head_ahead_m);
        const bool tr = pm.tv.translation;
        const char* verdict = !pm.ok ? "refused" : (tr ? "full" : "heading");
        double ed = nan, eds = nan, ea = nan, eas = nan;
        if (have_truth && pm.tv.n_inliers > 0) {
          ed = deg(rover::slam::geom::wrap(pm.tv.delta - tp.delta));
          eds = ed / deg(pm.tv.sd_delta);
          if (tr) {
            ea = deg(rover::slam::geom::wrap(pm.tv.alpha - tp.cam_alpha));
            eas = ea / deg(pm.tv.sd_alpha);
          }
        }
        std::fprintf(tsv, "%s\t%s\t%s\t", label.empty() ? A.rec.c_str() : label.c_str(), A.name.c_str(), B.name.c_str());
        if (have_truth)
          std::fprintf(tsv, "%.2f\t%.1f\t%.3f\t%.3f\t%.3f\t", deg(tp.delta), deg(tp.cam_alpha), tp.cam_len, tp.dx, tp.dy);
        else
          std::fputs("nan\tnan\tnan\tnan\tnan\t", tsv);
        std::fprintf(tsv, "%.2f\t%.3f\t%.3f\t%s\t", deg(odo_delta), odx, ody, verdict);
        std::string why = pm.ok ? (pm.tv.rotation_only ? "rotation_only" : pm.tv.heading_only ? "heading_only" : pm.tv.translation ? "" : "direction_unclaimed") : pm.why;
        for (char& ch : why)
          if (ch == '\t') ch = ' ';
        std::fprintf(tsv, "%s\t", why.c_str());
        std::fprintf(tsv, "%.2f\t%.2f\t%.1f\t%.1f\t%.2f\t%.2f\t%.1f\t%.1f\t", pm.tv.n_inliers > 0 ? deg(pm.tv.delta) : nan, deg(pm.tv.sd_delta), tr ? deg(pm.tv.alpha) : nan,
                     tr ? deg(pm.tv.sd_alpha) : nan, ed, eds, ea, eas);
        std::fprintf(tsv, "%d\t%d\t%d\t%.1f\t%.2f\t%d\t", pm.raw_matches, pm.unique_matches, pm.tv.n_inliers, pm.tv.az_span_deg, pm.tv.rot_fraction, pm.tv.second_inliers);
        std::fprintf(tsv, "%d\t%.3f\t%d\t%d\t%.2f\t%.1f\t%d\n", pm.sweep.conclusive ? 1 : 0, pm.sweep.violation, pm.sweep.violated, pm.sweep.judged_at_best, pm.sweep.lambda,
                     pm.sweep.peak_margin, pm.sweep.supported);
      }
      if (same && (all || pm.raw_matches >= 12)) {
        const SweepVerdict at_odo = check_pose(A.cs.rec.sweep, B.cs.rec.sweep, odo_delta, odx, ody, mp.sweep);
        std::printf("    sonar at odometry's placement (B at %.2f, %.2f m, %+.0f deg in A's frame): %s, supported %d, violated %d\n", odx, ody, deg(odo_delta),
                    at_odo.conclusive ? "conclusive" : "inconclusive", at_odo.supported, at_odo.violated);
      }
      rows.push_back(std::move(r));
    }
  }
  if (tsv != nullptr) std::fclose(tsv);
  if (!pic_dir.empty()) {
    make_dirs(pic_dir);
    std::vector<std::size_t> ord(rows.size());
    for (std::size_t i = 0; i < ord.size(); ++i) ord[i] = i;
    // best: accepted with the most inliers; most doubtful: refused or accepted with the fewest inliers but at least a dozen raw matches
    std::vector<std::size_t> best, doubt;
    std::sort(ord.begin(), ord.end(), [&](std::size_t x, std::size_t y) { return rows[x].pm.tv.n_inliers > rows[y].pm.tv.n_inliers; });
    for (std::size_t k : ord)
      if (rows[k].pm.ok && static_cast<int>(best.size()) < pic_n) best.push_back(k);
    std::sort(ord.begin(), ord.end(), [&](std::size_t x, std::size_t y) {
      const auto score = [&](std::size_t q) { return (rows[q].pm.ok ? 0 : 1000) + rows[q].pm.raw_matches - rows[q].pm.tv.n_inliers; };
      return score(x) > score(y);
    });
    for (std::size_t k : ord)
      if (rows[k].pm.raw_matches >= 12 && std::find(best.begin(), best.end(), k) == best.end() && static_cast<int>(doubt.size()) < pic_n) doubt.push_back(k);
    int n = 0;
    for (std::size_t k : best) {
      const std::string p = pic_dir + "/best-" + std::to_string(++n) + "-" + all_st[rows[k].i].name + "-" + all_st[rows[k].j].name + ".png";
      draw_pair(dec, all_st[rows[k].i], all_st[rows[k].j], rows[k].pm, p, false);
    }
    n = 0;
    for (std::size_t k : doubt) {
      const std::string p = pic_dir + "/doubtful-" + std::to_string(++n) + "-" + all_st[rows[k].i].name + "-" + all_st[rows[k].j].name + ".png";
      draw_pair(dec, all_st[rows[k].i], all_st[rows[k].j], rows[k].pm, p, false);
    }
  }
  if (bench && !all_st.empty()) {
    // The cost of matching a station against N stations (the same station repeated: the cost does not depend on what is in them).
    const StationRec& a = all_st[0].cs.rec;
    const StationRec& b = all_st[all_st.size() > 1 ? 1 : 0].cs.rec;
    using clk = std::chrono::steady_clock;
    auto ms_since = [](clk::time_point t) { return std::chrono::duration<double, std::milli>(clk::now() - t).count(); };
    std::size_t nd = 0;
    for (const KeyframeFeat& k : a.kf) nd += k.pts.size();
    std::vector<DescMatch> dm;
    const KeyframeFeat& k0 = a.kf[0];
    const KeyframeFeat& k1 = b.kf[b.kf.size() / 2];
    const int reps = 200;
    auto t = clk::now();
    for (int r = 0; r < reps; ++r) match_descriptors(k0.desc.data(), static_cast<int>(k0.pts.size()), k1.desc.data(), static_cast<int>(k1.pts.size()), mp.desc, &sc, &dm);
    const double one = ms_since(t) / reps;
    const double pairs = static_cast<double>(k0.pts.size()) * static_cast<double>(k1.pts.size());
    std::printf("\nbench: one keyframe pair %zu x %zu features: %.3f ms (%.2f ns per Hamming distance), ratio+mutual included\n", k0.pts.size(), k1.pts.size(), one,
                one * 1e6 / pairs);
    t = clk::now();
    int sink = 0;
    for (int r = 0; r < reps; ++r) sink += screen_score(a, b, mp, &sc);
    const double scr = ms_since(t) / reps;
    std::printf("bench: screen of one station pair (25 keyframe pairs of the strongest %d): %.3f ms -> 100 stations %.1f ms (score %d)\n", mp.screen_features, scr,
                scr * 100.0, sink);
    t = clk::now();
    PairMatch last;
    for (int r = 0; r < 20; ++r) last = match_pair(a, b, mp, &sc, false, 0, 0, 0);
    const double full = ms_since(t) / 20;
    std::printf("bench: full pair match (25 keyframe pairs, pooled RANSAC, second-motion and planar checks, sonar scan): %.2f ms\n", full);
    // OpenCV's brute-force matcher over the same pair
    {
      cv::Mat qa(static_cast<int>(k0.pts.size()), 32, CV_8U, const_cast<unsigned char*>(k0.desc.data()));
      cv::Mat tb(static_cast<int>(k1.pts.size()), 32, CV_8U, const_cast<unsigned char*>(k1.desc.data()));
      cv::Ptr<cv::BFMatcher> bf = cv::BFMatcher::create(cv::NORM_HAMMING, false);
      std::vector<std::vector<cv::DMatch>> knn;
      cv::setNumThreads(0);
      t = clk::now();
      for (int r = 0; r < reps; ++r) bf->knnMatch(qa, tb, knn, 2);
      const double cvms = ms_since(t) / reps;
      std::printf("bench: OpenCV BFMatcher(NORM_HAMMING).knnMatch(k=2) one thread, same pair: %.3f ms (%.2f ns per distance; ours also gives the mutual check)\n", cvms,
                  cvms * 1e6 / pairs);
    }
    std::printf("bench: estimate for 100 stations on this machine: screen %.0f ms, then %d full pair matches %.0f ms\n", scr * 100.0, mp.max_candidates,
                full * mp.max_candidates);
    (void)nd;
  }
  return 0;
}
