// slam-match: match the stations of recordings against each other, across recordings too (rover-bot#45). It replays each
// recording through the station detector and the keyframe choice exactly as roverslam does (replay.hpp, keyframe_collect.hpp),
// then runs the station matcher (station_match.hpp) over every pair of stations and prints what each pair gives: the matches,
// the inliers, the heading change and the direction with their sd, the sonar verdict. With --pictures DIR it writes, for the
// pairs asked for, a PNG with the two keyframes side by side and the inlier matches drawn. Nothing is written into the
// recordings; nothing is sent anywhere.
//
//   slam-match [--conf FILE] [--pictures DIR] [--picture-pairs N] [--bench] [--min-print N] REC_DIR...
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "corrector.hpp"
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

// How many of a pair's pooled matches the TRUE placement explains (the matcher's own gate, depths in front of both cameras), and the
// rms Sampson distance (mrad) of those: whether the truth was among the answers the pooled matches allowed.
void count_at_truth(const StationMatchParams& mp, const PairMatch& pm, double delta, double alpha, int* n, double* rms_mrad, int only_ka = -1, int only_kb = -1,
                    double dpan_a = 0, double dpan_b = 0) {
  *n = 0;
  double ss = 0;
  for (std::size_t pi_ = 0; pi_ < pm.pix.size(); ++pi_) {
    const PixelMatch& px = pm.pix[pi_];
    if (only_ka >= 0 && (pm.origin[pi_].ka != only_ka || pm.origin[pi_].kb != only_kb)) continue;
    geom::CameraIntrinsics ca = scaled_cam(mp, px.wa, px.ha), cb = scaled_cam(mp, px.wb, px.hb);
    ca.body_pitch_rad = px.pitch_a;
    ca.body_roll_rad = px.roll_a;
    cb.body_pitch_rad = px.pitch_b;
    cb.body_roll_rad = px.roll_b;
    geom::RayMatch m;
    m.a = geom::ray_from_pixel(ca, px.ua, px.va, px.pan_a + dpan_a);
    m.b = geom::ray_from_pixel(cb, px.ub, px.vb, px.pan_b + dpan_b);
    const geom::detail::Eval e = geom::detail::eval(m, delta, alpha);
    if (std::fabs(e.d) < mp.two_view.inlier_rad && e.depth_a > 0 && e.depth_b > 0) {
      ++*n;
      ss += e.d * e.d;
    }
  }
  *rms_mrad = *n > 0 ? 1000.0 * std::sqrt(ss / *n) : 0.0;
}

// --rays: one pair as the geometry saw it (the format is in the usage text).
void write_rays(std::FILE* f, const std::string& run, const StationRec& a, const StationRec& b, std::size_t i, std::size_t j, const StationMatchParams& mp, const PairMatch& pm,
                const twin::TruePair& tp, double odo_delta, double odo_dx, double odo_dy, double leg_var_h, double leg_var_p) {
  std::fprintf(f, "P\t%s\t%zu\t%zu\t%.6f\t%.6f\t%.5f\t%.6f\t%.5f\t%.5f\t%.4e\t%.4e\t%d\t%zu\t%s\n", run.c_str(), i, j, tp.delta, tp.cam_alpha, tp.cam_len, odo_delta, odo_dx,
               odo_dy, leg_var_h, leg_var_p, pm.ok ? 1 : 0, pm.origin.size(), pm.why);
  for (std::size_t k = 0; k < pm.origin.size(); ++k) {
    const PairMatch::Origin& o = pm.origin[k];
    const PixelMatch& px = pm.pix[k];
    const KeyframeFeat& ka = a.kf[static_cast<std::size_t>(o.ka)];
    const KeyframeFeat& kb = b.kf[static_cast<std::size_t>(o.kb)];
    const geom::Ray ra = keyframe_ray(mp, keyframe_cam(mp, ka), ka, static_cast<double>(px.ua), static_cast<double>(px.va));
    const geom::Ray rb = keyframe_ray(mp, keyframe_cam(mp, kb), kb, static_cast<double>(px.ub), static_cast<double>(px.vb));
    const int d = hamming256(&ka.desc[static_cast<std::size_t>(o.ia) * 32], &kb.desc[static_cast<std::size_t>(o.ib) * 32]);
    std::fprintf(f, "%d\t%d\t%.1f\t%.1f\t%.1f\t%.1f\t%.17g\t%.17g\t%.17g\t%.17g\t%.17g\t%.17g\t%d\t%d\n", o.ka, o.kb, static_cast<double>(px.ua), static_cast<double>(px.va),
                 static_cast<double>(px.ub), static_cast<double>(px.vb), ra.x, ra.y, ra.z, rb.x, rb.y, rb.z, d, k < pm.tv.inlier.size() && pm.tv.inlier[k] ? 1 : 0);
  }
}

// --graph: the recording's stations given to the corrector in order (corrector.hpp, the shipped settings with this run's matcher), and how far each
// station then is from the truth, against the estimate alone; both in the first station's frame. One line for the recording.
// out_path (--graph-out), when not empty: the graph itself, numbers only, to solve it again another way without the pictures: a line
//   N k odom_x odom_y odom_h true_x true_y true_h graph_x graph_y graph_h leg_x leg_y leg_h leg_var_x leg_var_y leg_var_h filter_var_x filter_var_y filter_var_h
// for each station (metres, radians; the leg from the station before, its variances as the graph has them and as the filter gave them), then
//   M i j delta sd_delta has_dir alpha sd_alpha weight rejected
// for each match edge (the sds as the graph has them).
void graph_against_truth(const std::vector<Named>& st, const std::vector<twin::TruthRow>& truth, const StationMatchParams& mp, const std::string& name,
                         const std::string& out_path, CorrectorConfig cfg) {
  if (st.size() < 2) return;
  cfg.match = mp;
  cfg.solve.head_ahead_m = mp.sweep.head_ahead_m;
  Corrector corr(cfg);
  int edges = 0;
  std::vector<std::array<double, 3>> filter_var(st.size());
  for (std::size_t s = 0; s < st.size(); ++s) {
    const StationRec& r = st[s].cs.rec;
    double leg[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};  // the growth of the filter's covariance, in the axes of the station before
    if (s > 0) {
      const StationRec& a = st[s - 1].cs.rec;
      const double c = std::cos(a.heading), n = std::sin(a.heading);
      const double xx = r.cov[0] - a.cov[0], xy = r.cov[1] - a.cov[1], yy = r.cov[4] - a.cov[4];
      leg[0] = std::max(0.0, c * c * xx + 2 * c * n * xy + n * n * yy);
      leg[4] = std::max(0.0, n * n * xx - 2 * c * n * xy + c * c * yy);
      leg[8] = std::max(0.0, r.cov[8] - a.cov[8]);
    }
    filter_var[s] = {leg[0], leg[4], leg[8]};
    edges += corr.add_station(r, Pose2{r.x, r.y, r.heading}, s > 0 ? leg : nullptr).edges_added;
  }
  if (!out_path.empty()) {
    std::FILE* f = std::fopen(out_path.c_str(), "w");
    if (f == nullptr) {
      std::fprintf(stderr, "slam-match: cannot write %s\n", out_path.c_str());
    } else {
      for (std::size_t s = 0; s < st.size(); ++s) {
        const int i = static_cast<int>(s);
        const Pose2 o = corr.odom_pose_of(i), g = corr.map_pose_of(i);
        const Pose2 leg = s > 0 ? between(corr.odom_pose_of(i - 1), o) : Pose2();
        const double* lc = corr.leg_cov_of(i);
        std::fprintf(f, "N %d %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g\n", i, o.x, o.y, o.h, truth[s].x, truth[s].y, truth[s].yaw, g.x, g.y,
                     g.h, leg.x, leg.y, leg.h, lc[0], lc[4], lc[8], filter_var[s][0], filter_var[s][1], filter_var[s][2]);
      }
      for (const graph::Edge& e : corr.graph().edges())
        if (e.kind == graph::Edge::kMatch)
          std::fprintf(f, "M %d %d %.9g %.9g %d %.9g %.9g %.4f %d\n", e.i, e.j, e.delta, e.sd_delta, e.has_dir ? 1 : 0, e.alpha, e.sd_alpha, e.weight, e.rejected ? 1 : 0);
      std::fclose(f);
    }
  }
  double sum[2] = {0, 0}, sq_h[2] = {0, 0}, last[2] = {0, 0};
  const Pose2 t0{truth[0].x, truth[0].y, truth[0].yaw};
  for (std::size_t s = 1; s < st.size(); ++s) {
    const Pose2 t = between(t0, Pose2{truth[s].x, truth[s].y, truth[s].yaw});
    for (int k = 0; k < 2; ++k) {
      const int i = static_cast<int>(s);
      const Pose2 e = k == 0 ? between(corr.odom_pose_of(0), corr.odom_pose_of(i)) : between(corr.map_pose_of(0), corr.map_pose_of(i));
      last[k] = std::hypot(e.x - t.x, e.y - t.y);
      sum[k] += last[k];
      const double h = deg(geom::wrap(e.h - t.h));
      sq_h[k] += h * h;
    }
  }
  const double n = static_cast<double>(st.size() - 1);
  std::printf("graph\t%s\tstations %zu\tedges %d\tplace mean m: estimate %.4f graph %.4f\tlast: %.4f %.4f\theading rms deg: %.3f %.3f\n", name.c_str(), st.size(), edges, sum[0] / n, sum[1] / n,
              last[0], last[1], std::sqrt(sq_h[0] / n), std::sqrt(sq_h[1] / n));
}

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
    "  --rays               (with --tsv and --truth) FILE.rays gets every pair the geometry judged with its pooled matches as rays: a line\n"
    "                       'P run i j true_delta true_alpha true_len odo_delta odo_dx odo_dy leg_var_h leg_var_p ok n why' (radians, m), then n lines\n"
    "                       'kf_a kf_b u_a v_a u_b v_b ax ay az bx by bz hamming inlier'; numbers only, to try another geometry without the pictures\n"
    "  --graph              (with --truth, one recording) the stations through the corrector's graph in order: their error against the truth's\n"
    "  --graph-out FILE     the same, and the graph itself into FILE (numbers: a line 'N ...' per station, 'M ...' per match edge)\n"
    "  --knob NAME=VALUE    (repeat) a matcher parameter for this run: min_leverage, self_twin_factor, self_twin_slack, inlier_rad, max_dist, ratio,\n"
    "                       min_az_span_deg, min_inliers, min_inlier_cells, max_sd_delta_deg, sd_floor_delta_deg, sd_floor_alpha_deg,\n"
    "                       odo_gate (0: off), odo_head_floor_deg, odo_head_k, odo_head_leg_gain, odo_place_floor_m, odo_k,\n"
    "                       planar_share, second_share (99: that check off); for --graph what a leg costs beside the filter's covariance (corrector.hpp):\n"
    "                       leg_m_per_m, leg_rad_per_leg, leg_rad_per_rad\n"
    "  --true-pans          (with --truth) stamp every keyframe with the head's true pan at its frame: separates the pan's share of the errors\n"
    "  --scan I:J           the sonar comparison of stations I and J (indices in the order printed, from 0) at every length, at the matcher's heading and\n"
    "                       direction; --scan-delta D / --scan-alpha A (degrees) put others in\n"
    "  --selfcheck       the rotation left between the keyframes of one station after their pans (the ray model's own test)\n"
    "  --pair I:J          (repeat) draw the two best keyframe pairs of stations I and J into --pictures, whatever the verdict\n"
    "  --label TEXT        the run's name in the first column of the rows (default: the recording's)\n";

bool draw_pair(GreyDecoder* dec, const Named& A, const Named& B, const PairMatch& pm, const std::string& path, bool inliers_only, std::size_t rank = 0) {
  // the keyframe pair with the most inliers (rank 0), or the next most (rank 1, ...)
  int best = -1, bi = -1;
  {
    std::vector<int> ord(pm.used.size());
    for (std::size_t i = 0; i < ord.size(); ++i) ord[i] = static_cast<int>(i);
    std::stable_sort(ord.begin(), ord.end(), [&](int x, int y) { return pm.used[static_cast<std::size_t>(x)].inliers > pm.used[static_cast<std::size_t>(y)].inliers; });
    if (rank < ord.size()) {
      best = ord[rank];
      bi = pm.used[static_cast<std::size_t>(best)].inliers;
    }
  }
  if (best >= 0 && bi <= 0 && rank == 0) best = -1;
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
  std::string truth_path, tsv_path, label, graph_out;
  std::vector<std::pair<int, int>> want_pairs;
  bool selfcheck = false, true_pans = false, dump_rays = false, graph = false, scan_alpha_set = false, scan_delta_set = false;
  double scan_alpha_deg = 0, scan_delta_deg = 0;
  std::vector<std::pair<int, int>> scan_pairs;
  std::vector<std::pair<std::string, double>> knobs;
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
    if (a == "--knob" && i + 1 < argc) {
      const std::string kv = argv[++i];
      const std::size_t eq = kv.find('=');
      if (eq == std::string::npos) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      knobs.emplace_back(kv.substr(0, eq), std::atof(kv.c_str() + eq + 1));
      continue;
    }
    if (a == "--selfcheck") {
      selfcheck = true;
      continue;
    }
    if (a == "--scan" && i + 1 < argc) {
      int si = -1, sj = -1;
      if (std::sscanf(argv[++i], "%d:%d", &si, &sj) != 2) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      scan_pairs.emplace_back(si, sj);
      continue;
    }
    if (a == "--scan-alpha" && i + 1 < argc) {
      scan_alpha_deg = std::atof(argv[++i]);
      scan_alpha_set = true;
      continue;
    }
    if (a == "--scan-delta" && i + 1 < argc) {
      scan_delta_deg = std::atof(argv[++i]);
      scan_delta_set = true;
      continue;
    }
    if (a == "--true-pans") {
      true_pans = true;
      continue;
    }
    if (a == "--graph") {
      graph = true;
      continue;
    }
    if (a == "--graph-out" && i + 1 < argc) {
      graph_out = argv[++i];
      graph = true;
      continue;
    }
    if (a == "--rays") {
      dump_rays = true;
      continue;
    }
    if (a == "--pair" && i + 1 < argc) {  // I:J, station numbers of the (single) recording: its two best keyframe pairs drawn into --pictures
      int pi_ = -1, pj_ = -1;
      if (std::sscanf(argv[++i], "%d:%d", &pi_, &pj_) != 2) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      want_pairs.emplace_back(pi_, pj_);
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
  std::fprintf(stderr, "slam-match: mount: %s\n", rover::slam::apply_recording_mount(&conf, recs[0]).c_str());  // the first recording's own (an old one: the old mast's)
  {  // and the floor scale it was driven with: with another one every leg of the estimate is too long or too short by the ratio
    const int fs = apply_recording_floor_scale(&conf, recs[0]);
    std::fprintf(stderr, "slam-match: floor scale: %s (%s)\n", conf.at("slam_floor_scale_permille").c_str(), fs > 0 ? "recording" : "settings");
  }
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
  {  // slam_cam_mount = pan: the head's measured mount, as the live matcher uses it (main.cpp)
    const CoreConfig cc = core_config_from(conf);
    mp.mounted = cc.camera.mounted;
    mp.mount = cc.camera.mount;
  }
  CorrectorConfig graph_cfg;  // --graph: the shipped corrector's, but for the leg_* knobs
  for (const std::pair<std::string, double>& kv : knobs) {  // --knob NAME=VALUE: a matcher parameter for one run (the table's A/B tests)
    const std::string& k = kv.first;
    const double v = kv.second;
    if (k == "min_leverage") mp.two_view.min_leverage = v;
    else if (k == "self_twin_factor") mp.self_twin_factor = v;
    else if (k == "self_twin_slack") mp.self_twin_slack = v;
    else if (k == "inlier_rad") mp.two_view.inlier_rad = v;
    else if (k == "min_az_span_deg") mp.two_view.min_az_span_deg = v;
    else if (k == "min_inliers") mp.two_view.min_inliers = static_cast<int>(v);
    else if (k == "min_iterations") mp.two_view.min_iterations = static_cast<int>(v);
    else if (k == "min_inlier_cells") mp.min_inlier_cells = static_cast<int>(v);
    else if (k == "max_sd_delta_deg") mp.two_view.max_sd_delta_deg = v;
    else if (k == "planar_share") mp.two_view.planar_share = v;
    else if (k == "second_share") mp.two_view.second_share = v;
    else if (k == "sd_floor_delta_deg") mp.two_view.sd_floor_delta_deg = v;
    else if (k == "sd_floor_alpha_deg") mp.two_view.sd_floor_alpha_deg = v;
    else if (k == "max_dist") mp.desc.max_dist = static_cast<int>(v);
    else if (k == "ratio") mp.desc.ratio = v;
    else if (k == "odo_gate") mp.odo_gate = v != 0.0;
    else if (k == "odo_head_floor_deg") mp.odo_head_floor_deg = v;
    else if (k == "odo_head_k") mp.odo_head_k = v;
    else if (k == "odo_head_leg_gain") mp.odo_head_leg_gain = v;
    else if (k == "odo_place_floor_m") mp.odo_place_floor_m = v;
    else if (k == "odo_k") mp.odo_k = v;
    else if (k == "leg_m_per_m") graph_cfg.odo_m_per_m = v;
    else if (k == "leg_rad_per_leg") graph_cfg.odo_rad_per_leg = v;
    else if (k == "leg_rad_per_rad") graph_cfg.odo_rad_per_rad = v;
    else {
      std::fprintf(stderr, "slam-match: unknown --knob %s\n", k.c_str());
      return 2;
    }
  }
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
    rule.pan_tau_ns = static_cast<std::int64_t>(std::stoi(conf.at("slam_pan_tau_ms"))) * 1000000LL;
    mp.sweep.pan_lag_ns = rule.pan_lag_ns;
    mp.sweep.pan_tau_ns = rule.pan_tau_ns;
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
  std::FILE* rays_out = nullptr;
  std::vector<twin::TruthRow> st_truth(all_st.size());
  if (have_truth)
    for (std::size_t i = 0; i < all_st.size(); ++i)  // the body is at rest from t_stop to t_end: the middle
      st_truth[i] = truth.at(all_st[i].cs.station.t_stop_ns + (all_st[i].cs.station.t_end_ns - all_st[i].cs.station.t_stop_ns) / 2);
  if (true_pans && have_truth) {  // the diagnostic: every keyframe stamped with the head's TRUE pan at the frame's time
    for (Named& n : all_st)
      for (std::size_t k = 0; k < n.cs.t_ns.size(); ++k) n.cs.rec.kf[k].pan_rad = truth.at(n.cs.t_ns[k]).pan_deg * 3.14159265358979323846 / 180.0;
  }
  if (!tsv_path.empty()) {
    tsv = std::fopen(tsv_path.c_str(), "w");
    if (tsv == nullptr) {
      std::fprintf(stderr, "slam-match: cannot write %s\n", tsv_path.c_str());
      return 1;
    }
    std::fputs("run\tA\tB\ttrue_delta\ttrue_alpha\ttrue_len\ttrue_dx\ttrue_dy\todo_delta\todo_dx\todo_dy\tverdict\twhy\test_delta\tsd_delta\test_alpha\tsd_alpha\t"
               "err_delta\terr_delta_sd\terr_alpha\terr_alpha_sd\traw\tunique\tinliers\taz_span\trot_fraction\tsecond_inl\t"
               "sonar_conclusive\tsonar_viol\tsonar_violated\tsonar_judged\tsonar_len\tsonar_peak\tsonar_supported\ttruth_inl\ttruth_rms_mrad\tcells\t"
               "odo_sd_h_leg\todo_sd_p_leg\n",
               tsv);
    if (have_truth && dump_rays) {
      rays_out = std::fopen((tsv_path + ".rays").c_str(), "w");
      if (rays_out == nullptr) {
        std::fprintf(stderr, "slam-match: cannot write %s.rays\n", tsv_path.c_str());
        return 1;
      }
    }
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
        int tn = 0;
        double trms = 0;
        if (have_truth) count_at_truth(mp, pm, tp.delta, tp.cam_alpha, &tn, &trms);
        std::fprintf(tsv, "%d\t%.3f\t%d\t%d\t%.2f\t%.1f\t%d\t%d\t%.2f\t%d\t", pm.sweep.conclusive ? 1 : 0, pm.sweep.violation, pm.sweep.violated, pm.sweep.judged_at_best, pm.sweep.lambda,
                     pm.sweep.peak_margin, pm.sweep.supported, tn, trms, pm.inlier_cells);
        double vh = 0, vp = 0;  // the leg's variance the odometry gate allows for (station_match.hpp odometry_disagrees)
        leg_variance(A.cs.rec, B.cs.rec, &vh, &vp);
        std::fprintf(tsv, "%.2f\t%.3f\n", deg(std::sqrt(vh)), std::sqrt(vp));
        if (rays_out != nullptr && have_truth && pm.unique_matches >= mp.two_view.min_matches)
          write_rays(rays_out, label.empty() ? A.rec : label, A.cs.rec, B.cs.rec, i, j, mp, pm, tp, odo_delta, odx, ody, vh, vp);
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
  if (rays_out != nullptr) std::fclose(rays_out);
  if (graph && have_truth && recs.size() == 1) graph_against_truth(all_st, st_truth, mp, label.empty() ? recs[0] : label, graph_out, graph_cfg);
  for (const std::pair<int, int>& sp : scan_pairs) {  // --scan I:J: the sonar comparison at every length, at the matcher's heading (and direction), and at the given one
    if (sp.first < 0 || sp.second < 0 || static_cast<std::size_t>(sp.first) >= all_st.size() || static_cast<std::size_t>(sp.second) >= all_st.size()) continue;
    const Row* row = nullptr;
    for (const Row& r : rows)
      if (static_cast<int>(r.i) == sp.first && static_cast<int>(r.j) == sp.second) row = &r;
    if (row == nullptr) continue;
    const StationRec& A = all_st[row->i].cs.rec;
    const StationRec& B = all_st[row->j].cs.rec;
    double delta = row->pm.tv.delta, alpha = row->pm.tv.translation ? row->pm.tv.alpha : 0.0;
    if (scan_alpha_set) alpha = scan_alpha_deg * 3.14159265358979323846 / 180.0;
    if (scan_delta_set) delta = scan_delta_deg * 3.14159265358979323846 / 180.0;
    std::printf("\nsonar scan %s -> %s at delta %+.1f deg, direction %+.1f deg (supported / violated / score = supported - 2 violated):\n", all_st[row->i].name.c_str(),
                all_st[row->j].name.c_str(), deg(delta), deg(alpha));
    for (double lam = 0.05; lam <= 3.0 + 1e-9; lam += 0.1) {
      int s = 0, w = 0;
      sweep_tally(A.sweep, B.sweep, delta, alpha, lam, mp.sweep, &s, &w);
      std::printf("  %.2f m: %3d / %3d / %4d%s\n", lam, s, w, s - 2 * w, (s + w >= mp.sweep.min_points) ? "" : "  (too few judged)");
    }
  }
  if (selfcheck) {
    // Within one station nothing moves but the head: two keyframes of a station are a pure rotation (the camera sits a few cm ahead of the
    // pan axis). The rotation the matches say between the keyframes, once the stamped pans are put in, is the pan error plus whatever else the
    // model gets wrong (the focal length, the optical axis): the cleanest test of the ray model there is.
    std::printf("\nselfcheck: the rotation left between two keyframes of one station after their stamped pans (0 = the rays agree)\n");
    std::vector<double> allres;
    for (std::size_t i = 0; i < all_st.size(); ++i) {
      const StationRec& rec = all_st[i].cs.rec;
      for (std::size_t a = 0; a < rec.kf.size(); ++a)
        for (std::size_t b = a + 1; b < rec.kf.size(); ++b) {
          const KeyframeFeat& ka = rec.kf[a];
          const KeyframeFeat& kb = rec.kf[b];
          std::vector<DescMatch> dm;
          match_descriptors(ka.desc.data(), static_cast<int>(ka.pts.size()), kb.desc.data(), static_cast<int>(kb.pts.size()), mp.desc, &sc, &dm);
          if (dm.size() < 12) continue;
          std::vector<geom::RayMatch> rm;
          const geom::CameraIntrinsics ca = keyframe_cam(mp, ka), cb = keyframe_cam(mp, kb);
          for (const DescMatch& m : dm) {
            geom::RayMatch q;
            q.a = geom::ray_from_pixel(ca, ka.pts[static_cast<std::size_t>(m.q)].x, ka.pts[static_cast<std::size_t>(m.q)].y, ka.pan_rad);
            q.b = geom::ray_from_pixel(cb, kb.pts[static_cast<std::size_t>(m.t)].x, kb.pts[static_cast<std::size_t>(m.t)].y, kb.pan_rad);
            rm.push_back(q);
          }
          double d = 0;
          const int n = geom::detail::rotation_inliers(rm, mp.two_view.inlier_rad * 1.5, &d);
          double tpa = std::nan(""), tpb = std::nan("");
          if (have_truth) {
            tpa = truth.at(all_st[i].cs.t_ns[a]).pan_deg;
            tpb = truth.at(all_st[i].cs.t_ns[b]).pan_deg;
          }
          std::printf("  %-8s kf %zu (pan %+5.1f, true %+5.1f) / kf %zu (pan %+5.1f, true %+5.1f): %3zu matches, %3d consistent with one rotation of %+6.2f deg (pan error difference %+5.2f)\n",
                      all_st[i].name.c_str(), a, deg(ka.pan_rad), tpa, b, deg(kb.pan_rad), tpb, dm.size(), n, deg(d), (kb.pan_rad * 180 / 3.14159265358979323846 - tpb) - (deg(ka.pan_rad) - tpa));
          if (n >= 12) allres.push_back(deg(d));
        }
    }
    if (!allres.empty()) {
      double s = 0, ss = 0;
      for (double v : allres) {
        s += v;
        ss += v * v;
      }
      std::printf("  %zu keyframe pairs: mean residual rotation %+.2f deg, rms %.2f deg\n", allres.size(), s / static_cast<double>(allres.size()), std::sqrt(ss / static_cast<double>(allres.size())));
    }
  }
  if (have_truth) {  // --pair: what the true placement explains, keyframe pair by keyframe pair, and the pan offsets that would explain more
    for (const std::pair<int, int>& wp : want_pairs)
      for (const Row& r : rows) {
        if (all_st[r.i].cs.station.id != static_cast<std::uint32_t>(wp.first) || all_st[r.j].cs.station.id != static_cast<std::uint32_t>(wp.second)) continue;
        const twin::TruePair tp = twin::true_pair(st_truth[r.i], st_truth[r.j], mp.sweep.head_ahead_m);
        std::printf("\nexplain %s -> %s: truth delta %+.1f alpha %+.1f len %.2f; estimate delta %+.1f alpha %+.1f\n", all_st[r.i].name.c_str(), all_st[r.j].name.c_str(),
                    deg(tp.delta), deg(tp.cam_alpha), tp.cam_len, deg(r.pm.tv.delta), deg(r.pm.tv.alpha));
        {  // the inlier matches of the keyframe pair with the most, and what the truth says of each
          int bi = -1, bk = 0;
          for (std::size_t k = 0; k < r.pm.used.size(); ++k)
            if (r.pm.used[k].inliers > bi) {
              bi = r.pm.used[k].inliers;
              bk = static_cast<int>(k);
            }
          if (bi > 0) {
            const PairMatch::Used& u = r.pm.used[static_cast<std::size_t>(bk)];
            std::printf("  inlier matches of kf %d / kf %d (u, v in A; u, v in B; residual at the estimate and at the truth in mrad; depths at the truth):\n", u.ka, u.kb);
            int shown = 0;
            for (std::size_t q = 0; q < r.pm.pix.size() && shown < 14; ++q) {
              if (r.pm.origin[q].ka != u.ka || r.pm.origin[q].kb != u.kb || q >= r.pm.tv.inlier.size() || !r.pm.tv.inlier[q]) continue;
              const PixelMatch& px = r.pm.pix[q];
              geom::CameraIntrinsics ca = scaled_cam(mp, px.wa, px.ha), cb = scaled_cam(mp, px.wb, px.hb);
              geom::RayMatch m;
              m.a = geom::ray_from_pixel(ca, px.ua, px.va, px.pan_a);
              m.b = geom::ray_from_pixel(cb, px.ub, px.vb, px.pan_b);
              const geom::detail::Eval e1 = geom::detail::eval(m, r.pm.tv.delta, r.pm.tv.alpha);
              const geom::detail::Eval e0 = geom::detail::eval(m, tp.delta, tp.cam_alpha);
              std::printf("    A (%4.0f,%4.0f) B (%4.0f,%4.0f)  est %+6.1f  truth %+7.1f   depth_a %+6.2f depth_b %+6.2f (unit t)\n", px.ua, px.va, px.ub, px.vb, 1000 * e1.d, 1000 * e0.d, e0.depth_a,
                          e0.depth_b);
              ++shown;
            }
          }
        }
        for (const PairMatch::Used& u : r.pm.used) {
          int n0 = 0;
          double rms0 = 0;
          count_at_truth(mp, r.pm, tp.delta, tp.cam_alpha, &n0, &rms0, u.ka, u.kb);
          int best = n0;
          double ba = 0, bb = 0;
          for (int ia = -12; ia <= 12; ++ia)
            for (int ib = -12; ib <= 12; ++ib) {
              int n = 0;
              double rms = 0;
              count_at_truth(mp, r.pm, tp.delta, tp.cam_alpha, &n, &rms, u.ka, u.kb, ia * 0.5 * 3.14159265358979323846 / 180.0, ib * 0.5 * 3.14159265358979323846 / 180.0);
              if (n > best) {
                best = n;
                ba = ia * 0.5;
                bb = ib * 0.5;
              }
            }
          std::printf("  kf %d (pan %+.0f) / kf %d (pan %+.0f): %3d matches, %3d inliers at the estimate, %3d at the truth, %3d at the truth with pans moved by (%+.1f, %+.1f) deg\n", u.ka,
                      deg(all_st[r.i].cs.rec.kf[static_cast<std::size_t>(u.ka)].pan_rad), u.kb, deg(all_st[r.j].cs.rec.kf[static_cast<std::size_t>(u.kb)].pan_rad), u.matches,
                      u.inliers, n0, best, ba, bb);
        }
      }
  }
  if (!pic_dir.empty() && !want_pairs.empty()) {
    make_dirs(pic_dir);
    for (const std::pair<int, int>& wp : want_pairs)
      for (const Row& r : rows) {
        if (all_st[r.i].cs.station.id != static_cast<std::uint32_t>(wp.first) || all_st[r.j].cs.station.id != static_cast<std::uint32_t>(wp.second)) continue;
        for (std::size_t rank = 0; rank < 2; ++rank)
          draw_pair(dec, all_st[r.i], all_st[r.j], r.pm,
                    pic_dir + "/pair-" + all_st[r.i].name + "-" + all_st[r.j].name + "-" + std::to_string(rank) + ".png", false, rank);
      }
  }
  if (!pic_dir.empty() && want_pairs.empty()) {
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
