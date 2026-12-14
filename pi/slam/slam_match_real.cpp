// slam-match-real: the station matcher against the REAL truth of the printed board (rover-bot#45, docs/2026-12-07-match-real.md).
//
//   slam-match-real --windows windows.tsv [--masks masks.tsv] [--out PREFIX] [--draw A:B ...] [--pictures DIR] [--conf FILE] [--knob K=V ...] REC_DIR...
//
// windows.tsv is tools/match_real_truth.py's: rest windows of the real recordings (the wheels not driven) with the body's true pose in
// the floor frame from the board (or the floor tag). Each window is made into a station exactly as roverslam makes one: a Station with
// the State samples of the window as its sweep, the keyframes chosen by choose_keyframes (keyframe.hpp: the sharpest frame near each pan
// angle, the pan through head_pan_at), the corners found by the same ORB (orb_describer.cpp), through KeyframeCollector. Every pair of
// windows is then matched by match_pair in four variants (the board's area kept in or masked out of the features; the level camera
// or the head's measured mount) and one row per pair and variant is written to PREFIX-<mask>-<mount>.tsv with the true relative pose,
// its uncertainty and the matcher's answer. Recordings are only read; nothing is sent anywhere.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "keyframe_collect.hpp"
#include "keyframe_features_io.hpp"
#include "map_files.hpp"
#include "match_truth.hpp"
#include "orb_describer.hpp"
#include "replay.hpp"
#include "../vision/cv.hpp"
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
#include "tj_decoder.hpp"
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
#include "jpeg_decoder.hpp"
#endif

namespace {

using namespace rover::slam;

double deg(double r) { return r * 180.0 / kPi; }

std::vector<std::string> split_tab(const std::string& line) {
  std::vector<std::string> out;
  std::string cur;
  for (char c : line) {
    if (c == '\t') {
      out.push_back(cur);
      cur.clear();
    } else if (c != '\r' && c != '\n') {
      cur += c;
    }
  }
  out.push_back(cur);
  return out;
}

struct Table {
  std::vector<std::string> head;
  std::vector<std::vector<std::string>> rows;
  int col(const std::string& n) const {
    for (std::size_t i = 0; i < head.size(); ++i)
      if (head[i] == n) return static_cast<int>(i);
    return -1;
  }
};

bool read_table(const std::string& path, Table* t) {
  std::ifstream in(path);
  if (!in) return false;
  std::string line;
  bool first = true;
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    if (first) {
      t->head = split_tab(line);
      first = false;
    } else {
      t->rows.push_back(split_tab(line));
    }
  }
  return !first;
}

struct Win {
  int id = 0;
  std::string rec;
  double t0 = 0, t1 = 0;  // boot seconds
  std::string src;
  double x = 0, y = 0, yaw_deg = 0, sd_xy_mm = 0, sd_yaw_deg = 0;
  std::string pans;
};

std::vector<Win> read_windows(const std::string& path) {
  Table t;
  std::vector<Win> out;
  if (!read_table(path, &t)) return out;
  const int cw = t.col("win"), cr = t.col("rec"), c0 = t.col("t0_boot_s"), c1 = t.col("t1_boot_s"), cs = t.col("src"), cx = t.col("x_m"), cy = t.col("y_m"), cyaw = t.col("yaw_deg"),
            csxy = t.col("sd_xy_mm"), csyaw = t.col("sd_yaw_deg"), cp = t.col("pans");
  for (const std::vector<std::string>& r : t.rows) {
    Win w;
    w.id = std::atoi(r[static_cast<std::size_t>(cw)].c_str());
    w.rec = r[static_cast<std::size_t>(cr)];
    w.t0 = std::atof(r[static_cast<std::size_t>(c0)].c_str());
    w.t1 = std::atof(r[static_cast<std::size_t>(c1)].c_str());
    w.src = r[static_cast<std::size_t>(cs)];
    w.x = std::atof(r[static_cast<std::size_t>(cx)].c_str());
    w.y = std::atof(r[static_cast<std::size_t>(cy)].c_str());
    w.yaw_deg = std::atof(r[static_cast<std::size_t>(cyaw)].c_str());
    w.sd_xy_mm = std::atof(r[static_cast<std::size_t>(csxy)].c_str());
    w.sd_yaw_deg = std::atof(r[static_cast<std::size_t>(csyaw)].c_str());
    if (cp >= 0) w.pans = r[static_cast<std::size_t>(cp)];
    out.push_back(w);
  }
  return out;
}

// The printed board's and the floor tag's outlines in a frame's pixels (648 x 486), by the frame's boot time.
struct FrameMask {
  double t = 0;
  std::vector<cv::Point2f> board, tag;
};

std::vector<cv::Point2f> parse_poly(const std::string& s) {
  std::vector<cv::Point2f> p;
  if (s == "-" || s.empty()) return p;
  std::vector<double> v;
  std::stringstream ss(s);
  std::string tok;
  while (std::getline(ss, tok, ',')) v.push_back(std::atof(tok.c_str()));
  for (std::size_t i = 0; i + 1 < v.size(); i += 2) p.emplace_back(static_cast<float>(std::max(-1e5, std::min(1e5, v[i]))), static_cast<float>(std::max(-1e5, std::min(1e5, v[i + 1]))));
  return p;
}

std::map<std::string, std::vector<FrameMask>> read_masks(const std::string& path) {
  std::map<std::string, std::vector<FrameMask>> out;
  Table t;
  if (!read_table(path, &t)) return out;
  const int cr = t.col("rec"), ct = t.col("t_boot_s"), cb = t.col("board"), cg = t.col("tag");
  for (const std::vector<std::string>& r : t.rows) {
    FrameMask m;
    m.t = std::atof(r[static_cast<std::size_t>(ct)].c_str());
    m.board = parse_poly(r[static_cast<std::size_t>(cb)]);
    m.tag = parse_poly(r[static_cast<std::size_t>(cg)]);
    out[r[static_cast<std::size_t>(cr)]].push_back(std::move(m));
  }
  for (auto& kv : out) std::sort(kv.second.begin(), kv.second.end(), [](const FrameMask& a, const FrameMask& b) { return a.t < b.t; });
  return out;
}

const FrameMask* nearest_mask(const std::vector<FrameMask>& v, double t) {
  if (v.empty()) return nullptr;
  auto it = std::lower_bound(v.begin(), v.end(), t, [](const FrameMask& m, double x) { return m.t < x; });
  const FrameMask* best = nullptr;
  if (it != v.end()) best = &*it;
  if (it != v.begin() && (best == nullptr || std::fabs((it - 1)->t - t) < std::fabs(best->t - t))) best = &*(it - 1);
  return best != nullptr && std::fabs(best->t - t) < 0.02 ? best : nullptr;
}

// A station per window, made as roverslam makes one; windows are handed to the collector once a second has passed after their end.
class WinRunner : public FrameTap, public StateTap {
 public:
  WinRunner(GreyDecoder* dec, KeyframeDescriber* d, const KeyframeRule& rule, const StationMatchParams& mp, std::vector<Win> wins, double pan_sign)
      : kc_(dec, d, rule, mp), pending_(std::move(wins)), pan_sign_(pan_sign) {}

  void on_frame(std::int64_t t_ns, const unsigned char* jpeg, std::size_t n, const unsigned char* grey, int w, int h) override {
    kc_.on_frame(t_ns, jpeg, n, grey, w, h);
    ++frames_;
    flush(t_ns, false);
  }
  void on_state(std::int64_t t_ns, const BusState& s) override {
    if (!s.have_pan) return;
    SweepSample q;
    q.t_ns = t_ns;
    q.pan_deg = static_cast<float>(pan_sign_ * static_cast<double>(s.pan_applied_deg));
    q.range_cm = s.have_range ? s.range_cm : -1.0f;
    states_.push_back(q);
  }
  void finish() { flush(0, true); }

  std::vector<CollectedStation>& stations() { return kc_.stations(); }
  const std::vector<Win>& emitted() const { return emitted_; }
  std::uint64_t frames() const { return frames_; }

 private:
  void flush(std::int64_t now_ns, bool all) {
    for (std::size_t i = 0; i < pending_.size();) {
      const Win& w = pending_[i];
      const std::int64_t t1 = static_cast<std::int64_t>(std::llround(w.t1 * 1e9));
      if (all || now_ns > t1 + 1050000000LL) {
        emit(w);
        pending_.erase(pending_.begin() + static_cast<long>(i));
      } else {
        ++i;
      }
    }
  }
  void emit(const Win& w) {
    auto st = std::make_unique<Station>();
    st->id = static_cast<std::uint32_t>(w.id);
    st->t_stop_ns = static_cast<std::int64_t>(std::llround(w.t0 * 1e9));
    st->t_end_ns = static_cast<std::int64_t>(std::llround(w.t1 * 1e9));
    float lo = 1e9f, hi = -1e9f;
    std::uint32_t n = 0;
    for (const SweepSample& s : states_) {
      if (s.t_ns < st->t_stop_ns || s.t_ns > st->t_end_ns || n >= kMaxSweep) continue;
      st->sweep[n++] = s;
      lo = std::min(lo, s.pan_deg);
      hi = std::max(hi, s.pan_deg);
    }
    st->n_sweep = n;
    st->pan_min_deg = lo;
    st->pan_max_deg = hi;
    kc_.on_station(*st);
    emitted_.push_back(w);
  }

  KeyframeCollector kc_;
  std::vector<Win> pending_, emitted_;
  std::vector<SweepSample> states_;
  double pan_sign_;
  std::uint64_t frames_ = 0;
};

// ORB with the parameters of orb_describer.cpp and a mask (255: look here).
bool masked_orb(const unsigned char* grey, int w, int h, const cv::Mat& mask, FeatureSet* out) {
  static cv::Ptr<cv::ORB> orb = cv::ORB::create(static_cast<int>(kMaxFeatures), 1.2f, 8, 31, 0, 2, cv::ORB::HARRIS_SCORE, 31, 20);
  const cv::Mat img(h, w, CV_8UC1, const_cast<unsigned char*>(grey));
  std::vector<cv::KeyPoint> kps;
  cv::Mat desc;
  orb->detectAndCompute(img, mask, kps, desc);
  out->points.clear();
  out->descriptors.clear();
  out->width = w;
  out->height = h;
  if (desc.empty() || desc.cols != static_cast<int>(kDescriptorBytes) || desc.rows != static_cast<int>(kps.size())) return kps.empty();
  for (const cv::KeyPoint& k : kps) {
    KeyPointRec r;
    r.x = k.pt.x;
    r.y = k.pt.y;
    r.size = k.size;
    r.angle = k.angle;
    r.response = k.response;
    r.octave = k.octave;
    out->points.push_back(r);
  }
  out->descriptors.resize(kps.size() * kDescriptorBytes);
  for (int i = 0; i < desc.rows; ++i) std::memcpy(out->descriptors.data() + static_cast<std::size_t>(i) * kDescriptorBytes, desc.ptr(i), kDescriptorBytes);
  return true;
}

// What is known of a keyframe's picture: where the board and the tag are in it.
struct KfMarks {
  std::vector<cv::Point2f> board, tag;
  double t = 0;
  bool have = false;
};

struct WinStation {
  Win win;
  CollectedStation cs;
  std::vector<KfMarks> marks;       // per keyframe
  StationRec masked;                // the features with the board's and the tag's area left out
  std::vector<int> n_plain, n_masked, n_on_board;  // per keyframe: features, features with the area masked, plain features on the area
  int nkf() const { return static_cast<int>(cs.rec.kf.size()); }
};

bool in_poly(const std::vector<cv::Point2f>& p, float x, float y, double margin) {
  if (p.size() < 3) return false;
  return cv::pointPolygonTest(p, cv::Point2f(x, y), true) >= -margin;
}

cv::Mat make_mask(int w, int h, const KfMarks& m, int dilate_px) {
  cv::Mat mask(h, w, CV_8UC1, cv::Scalar(255));
  const double s = static_cast<double>(w) / 648.0;
  for (const std::vector<cv::Point2f>* poly : {&m.board, &m.tag}) {
    if (poly->size() < 3) continue;
    std::vector<cv::Point> pts;
    for (const cv::Point2f& p : *poly) pts.emplace_back(static_cast<int>(std::lround(p.x * s)), static_cast<int>(std::lround(p.y * s)));
    cv::fillConvexPoly(mask, pts, cv::Scalar(0));
  }
  if (dilate_px > 0) {
    // the zero area grows by dilate_px: erode the 255 area
    const cv::Mat k = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(2 * dilate_px + 1, 2 * dilate_px + 1));
    cv::erode(mask, mask, k);
  }
  return mask;
}

struct Variant {
  const char* name;      // "plain" / "masked"
  const char* mount;     // "level" / "pan"
  bool masked;
  bool mounted;
};

bool draw_match(GreyDecoder* dec, const WinStation& A, const WinStation& B, const StationMatchParams& mp, const PairMatch& pm, const std::string& path, bool masked_view, int rank) {
  std::vector<int> ord(pm.used.size());
  for (std::size_t i = 0; i < ord.size(); ++i) ord[i] = static_cast<int>(i);
  std::stable_sort(ord.begin(), ord.end(), [&](int x, int y) { return pm.used[static_cast<std::size_t>(x)].inliers > pm.used[static_cast<std::size_t>(y)].inliers; });
  if (static_cast<std::size_t>(rank) >= ord.size()) return false;
  const PairMatch::Used& u = pm.used[static_cast<std::size_t>(ord[static_cast<std::size_t>(rank)])];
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
  // the outlines of the board (cyan) and the tag (yellow) as the mask knows them
  for (int side = 0; side < 2; ++side) {
    const KfMarks& m = side == 0 ? A.marks[static_cast<std::size_t>(u.ka)] : B.marks[static_cast<std::size_t>(u.kb)];
    cv::Mat half = side == 0 ? img(cv::Rect(0, 0, wa, ha)) : img(cv::Rect(wa + 8, 0, wb, hb));  // drawn in the picture's own half: an outline outside it is clipped
    for (int k = 0; k < 2; ++k) {
      const std::vector<cv::Point2f>& poly = k == 0 ? m.board : m.tag;
      if (poly.size() < 3) continue;
      std::vector<cv::Point> pts;
      for (const cv::Point2f& p : poly) pts.emplace_back(static_cast<int>(std::lround(p.x)), static_cast<int>(std::lround(p.y)));
      cv::polylines(half, pts, true, k == 0 ? cv::Scalar(255, 255, 0) : cv::Scalar(0, 220, 255), 1);
    }
  }
  const KeyframeFeat& ka = (masked_view ? A.masked : A.cs.rec).kf[static_cast<std::size_t>(u.ka)];
  const KeyframeFeat& kb = (masked_view ? B.masked : B.cs.rec).kf[static_cast<std::size_t>(u.kb)];
  (void)mp;
  int drawn_in = 0, drawn_out = 0;
  for (std::size_t i = 0; i < pm.origin.size(); ++i) {
    const PairMatch::Origin& o = pm.origin[i];
    if (o.ka != u.ka || o.kb != u.kb) continue;
    const bool in = i < pm.tv.inlier.size() && pm.tv.inlier[i];
    if (!in && drawn_out >= 40) continue;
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
  std::vector<unsigned char> rgb(static_cast<std::size_t>(W) * static_cast<std::size_t>(H) * 3);
  for (int y = 0; y < H; ++y)
    for (int x = 0; x < W; ++x) {
      const cv::Vec3b v = img.at<cv::Vec3b>(y, x);
      unsigned char* d = &rgb[(static_cast<std::size_t>(y) * static_cast<std::size_t>(W) + static_cast<std::size_t>(x)) * 3];
      d[0] = v[2];
      d[1] = v[1];
      d[2] = v[0];
    }
  return write_png(path, W, H, 3, rgb.data());
}

const char* kUsage =
    "usage: slam-match-real --windows windows.tsv [--masks masks.tsv] [--out PREFIX] [--draw A:B] [--draw-mask plain|masked] [--draw-mount level|pan]\n"
    "                       [--pictures DIR] [--conf FILE] [--knob NAME=VALUE] [--no-sonar] REC_DIR...\n"
    "  --windows FILE   tools/match_real_truth.py's rest windows with the board's truth\n"
    "  --masks FILE     its per-frame outlines of the board and the tag (needed for the masked variants)\n"
    "  --out PREFIX     the tables: PREFIX-plain-level.tsv, -plain-pan.tsv, -masked-level.tsv, -masked-pan.tsv, and PREFIX-keyframes.tsv\n"
    "  --draw A:B       (repeat) the picture of windows A and B (ids of windows.tsv): the keyframe pairs with the most and the next most inliers\n"
    "  --knob NAME=VALUE  a matcher parameter for the run (slam-match's list)\n"
    "  --export FILE --export-win ID:PAN,PAN,.. (repeat) [--export-mask masked|plain]   the features of the keyframes nearest those pans (test_match_real's data)\n";

}  // namespace

int main(int argc, char** argv) {
  std::vector<std::string> recs;
  std::string win_path, mask_path, out_prefix, pic_dir, conf_path, draw_mask = "masked", draw_mount = "pan";
  std::vector<std::pair<int, int>> draws;
  std::vector<std::pair<int, std::vector<double>>> export_wins;
  std::string export_path;
  bool export_masked = true;
  std::vector<std::pair<std::string, double>> knobs;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--windows" && i + 1 < argc) win_path = argv[++i];
    else if (a == "--masks" && i + 1 < argc) mask_path = argv[++i];
    else if (a == "--out" && i + 1 < argc) out_prefix = argv[++i];
    else if (a == "--pictures" && i + 1 < argc) pic_dir = argv[++i];
    else if (a == "--conf" && i + 1 < argc) conf_path = argv[++i];
    else if (a == "--draw-mask" && i + 1 < argc) draw_mask = argv[++i];
    else if (a == "--draw-mount" && i + 1 < argc) draw_mount = argv[++i];
    else if (a == "--export" && i + 1 < argc) export_path = argv[++i];
    else if (a == "--export-mask" && i + 1 < argc) export_masked = std::string(argv[++i]) == "masked";
    else if (a == "--export-win" && i + 1 < argc) {  // ID:PAN,PAN,...
      const std::string s = argv[++i];
      const std::size_t c = s.find(':');
      if (c == std::string::npos) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      std::vector<double> pans;
      std::stringstream ss(s.substr(c + 1));
      std::string tok;
      while (std::getline(ss, tok, ',')) pans.push_back(std::atof(tok.c_str()));
      export_wins.emplace_back(std::atoi(s.c_str()), pans);
    } else if (a == "--draw" && i + 1 < argc) {
      int x = 0, y = 0;
      if (std::sscanf(argv[++i], "%d:%d", &x, &y) == 2) draws.emplace_back(x, y);
    } else if (a == "--knob" && i + 1 < argc) {
      const std::string kv = argv[++i];
      const std::size_t eq = kv.find('=');
      if (eq == std::string::npos) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      knobs.emplace_back(kv.substr(0, eq), std::atof(kv.c_str() + eq + 1));
    } else if (!a.empty() && a[0] != '-') recs.push_back(a);
    else {
      std::fputs(kUsage, stderr);
      return 2;
    }
  }
  if (recs.empty() || win_path.empty()) {
    std::fputs(kUsage, stderr);
    return 2;
  }
  if (!conf_path.empty()) setenv("ROVER_CONF", conf_path.c_str(), 1);
  rover_conf::Conf conf = rover_conf::read("slam-match-real");
  std::fprintf(stderr, "slam-match-real: mount: %s\n", rover::slam::apply_recording_mount(&conf, recs[0]).c_str());  // the first recording's own (an old one: the old mast's)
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
    std::fputs("slam-match-real: no JPEG decoder in this build\n", stderr);
    return 1;
  }
  const std::vector<Win> wins = read_windows(win_path);
  if (wins.empty()) {
    std::fprintf(stderr, "slam-match-real: no windows in %s\n", win_path.c_str());
    return 1;
  }
  const std::map<std::string, std::vector<FrameMask>> masks = mask_path.empty() ? std::map<std::string, std::vector<FrameMask>>() : read_masks(mask_path);

  StationMatchParams mp;  // level: the single level camera of the matcher's defaults
  mp.cam.tilt_rad = 0;
  mp.cam.roll_rad = 0;
  mp.cam.f = std::stod(conf.at("slam_cam_focal_px"));
  for (const std::pair<std::string, double>& kv : knobs) {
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
    else if (k == "sd_floor_delta_deg") mp.two_view.sd_floor_delta_deg = v;
    else if (k == "sd_floor_alpha_deg") mp.two_view.sd_floor_alpha_deg = v;
    else if (k == "max_dist") mp.desc.max_dist = static_cast<int>(v);
    else if (k == "ratio") mp.desc.ratio = v;
    else {
      std::fprintf(stderr, "slam-match-real: unknown --knob %s\n", k.c_str());
      return 2;
    }
  }
  StationMatchParams mp_pan = mp;  // the head's measured mount
  mp_pan.mounted = true;
  mp_pan.mount.axis_pitch = std::stod(conf.at("slam_mount_axis_pitch_decideg")) / 10.0 * kPi / 180.0;
  mp_pan.mount.axis_roll = std::stod(conf.at("slam_mount_axis_roll_decideg")) / 10.0 * kPi / 180.0;
  mp_pan.mount.mount_pitch = std::stod(conf.at("slam_mount_pitch_decideg")) / 10.0 * kPi / 180.0;
  mp_pan.mount.mount_roll = std::stod(conf.at("slam_mount_roll_decideg")) / 10.0 * kPi / 180.0;
  mp_pan.mount.gain = std::stod(conf.at("slam_mount_gain_permille")) / 1000.0;
  mp_pan.mount.lens_ahead_m = std::stod(conf.at("slam_mount_lens_ahead_mm")) / 1000.0;
  mp_pan.mount.pivot_height_m = std::stod(conf.at("slam_mount_height_mm")) / 1000.0;

  std::vector<WinStation> sts;
  for (const std::string& dir : recs) {
    std::string base = dir;
    while (!base.empty() && base.back() == '/') base.pop_back();
    const std::size_t sl = base.find_last_of('/');
    if (sl != std::string::npos) base = base.substr(sl + 1);
    std::vector<Win> mine;
    for (const Win& w : wins)
      if (w.rec == base) mine.push_back(w);
    if (mine.empty()) continue;
    ReplayOptions opt;
    opt.core = core_config_from(conf);
    opt.threads = std::stoi(conf.at("slam_cv_threads"));
    opt.decoder = dec;
    KeyframeRule rule;
    rule.pan_lag_ns = map_config_from(opt.core).pan_lag_ns;
    rule.pan_tau_ns = static_cast<std::int64_t>(std::stoi(conf.at("slam_pan_tau_ms"))) * 1000000LL;
    mp.sweep.pan_lag_ns = rule.pan_lag_ns;
    mp.sweep.pan_tau_ns = rule.pan_tau_ns;
    mp_pan.sweep = mp.sweep;
    std::unique_ptr<KeyframeDescriber> describer = make_orb_describer(500);
    WinRunner runner(dec, describer.get(), rule, mp, mine, opt.core.pan_sign);
    opt.frame_tap = &runner;
    opt.state_tap = &runner;
    TeeSink tee(nullptr, nullptr);
    const ReplayResult r = replay_recording(dir, opt, &tee);
    runner.finish();
    if (!r.ok) {
      std::fprintf(stderr, "slam-match-real: %s: %s\n", dir.c_str(), r.error.c_str());
      return 1;
    }
    std::vector<CollectedStation>& cs = runner.stations();
    for (std::size_t k = 0; k < cs.size(); ++k) {
      WinStation ws;
      ws.win = runner.emitted()[k];
      ws.cs = std::move(cs[k]);
      sts.push_back(std::move(ws));
    }
    std::fprintf(stderr, "%s: %llu frames, %zu windows\n", base.c_str(), static_cast<unsigned long long>(runner.frames()), mine.size());
  }

  // The masked features of every keyframe (the same keyframes, the corners found outside the board's and the tag's area).
  std::vector<unsigned char> grey(1280 * 960);
  std::FILE* kft = nullptr;
  if (!out_prefix.empty()) {
    kft = std::fopen((out_prefix + "-keyframes.tsv").c_str(), "w");
    if (kft != nullptr) std::fputs("win\trec\tkf\tt_boot_s\tpan_deg\tfeatures\tfeatures_on_board\tfeatures_masked\tboard_visible\n", kft);
  }
  for (WinStation& ws : sts) {
    ws.masked = ws.cs.rec;
    const auto mit = masks.find(ws.win.rec);
    for (std::size_t k = 0; k < ws.cs.rec.kf.size(); ++k) {
      KfMarks mk;
      mk.t = static_cast<double>(ws.cs.t_ns[k]) / 1e9;
      if (mit != masks.end()) {
        const FrameMask* fm = nearest_mask(mit->second, mk.t);
        if (fm != nullptr) {
          mk.board = fm->board;
          mk.tag = fm->tag;
          mk.have = true;
        }
      }
      ws.marks.push_back(mk);
      KeyframeFeat& kf = ws.masked.kf[k];
      const KeyframeFeat& pk = ws.cs.rec.kf[k];
      int on_board = 0;
      for (const KeyPointRec& p : pk.pts)
        if (in_poly(mk.board, p.x, p.y, 24.0) || in_poly(mk.tag, p.x, p.y, 24.0)) ++on_board;
      ws.n_plain.push_back(static_cast<int>(pk.pts.size()));
      ws.n_on_board.push_back(on_board);
      int w = 0, h = 0;
      if (mk.have && dec->decode_full_grey(ws.cs.jpeg[k].data(), ws.cs.jpeg[k].size(), grey.data(), grey.size(), &w, &h)) {
        const cv::Mat mask = make_mask(w, h, mk, 24);
        FeatureSet fs;
        if (masked_orb(grey.data(), w, h, mask, &fs)) {
          kf.pts = fs.points;
          kf.desc = fs.descriptors;
        }
      }
      ws.n_masked.push_back(static_cast<int>(kf.pts.size()));
      if (kft != nullptr)
        std::fprintf(kft, "%d\t%s\t%zu\t%.3f\t%.1f\t%d\t%d\t%d\t%d\n", ws.win.id, ws.win.rec.c_str(), k, mk.t, deg(pk.pan_rad), ws.n_plain.back(), on_board, ws.n_masked.back(),
                     (!mk.board.empty()) ? 1 : 0);
    }
    ws.masked.finish(mp.screen_features);
  }
  if (kft != nullptr) std::fclose(kft);
  if (!export_path.empty()) {  // --export: the features of the keyframes nearest the asked pans of the asked windows (test_match_real's data)
    std::vector<StoredKeyframe> out;
    for (const std::pair<int, std::vector<double>>& ew : export_wins)
      for (const WinStation& ws : sts) {
        if (ws.win.id != ew.first) continue;
        for (double want : ew.second) {
          int best = -1;
          double bd = 1e9;
          for (std::size_t k = 0; k < ws.cs.rec.kf.size(); ++k) {
            const double d = std::fabs(deg(ws.cs.rec.kf[k].pan_rad) - want);
            if (d < bd) {
              bd = d;
              best = static_cast<int>(k);
            }
          }
          if (best < 0 || bd > 5.0) continue;
          const KeyframeFeat& kf = (export_masked ? ws.masked : ws.cs.rec).kf[static_cast<std::size_t>(best)];
          StoredKeyframe s;
          s.group = ws.win.id;
          s.pan_deg = static_cast<float>(deg(kf.pan_rad));
          s.width = kf.width;
          s.height = kf.height;
          s.pts = kf.pts;
          s.desc = kf.desc;
          out.push_back(std::move(s));
        }
      }
    std::fprintf(stderr, "export: %zu keyframes to %s: %s\n", out.size(), export_path.c_str(), write_keyframe_features(export_path, out) ? "written" : "FAILED");
  }

  const Variant variants[4] = {{"plain", "level", false, false}, {"plain", "pan", false, true}, {"masked", "level", true, false}, {"masked", "pan", true, true}};
  MatchScratch sc;
  for (const Variant& v : variants) {
    const StationMatchParams& p = v.mounted ? mp_pan : mp;
    std::FILE* f = nullptr;
    if (!out_prefix.empty()) f = std::fopen((out_prefix + "-" + v.name + "-" + v.mount + ".tsv").c_str(), "w");
    if (f != nullptr)
      std::fputs("variant\tA\tB\tkind\trecA\trecB\tsrcA\tsrcB\tkfA\tkfB\ttrue_delta\ttrue_alpha\ttrue_len\ttrue_dx\ttrue_dy\ttrue_sd_delta\ttrue_sd_alpha\ttrue_sd_len_mm\tverdict\twhy\test_delta\tsd_delta\t"
                 "est_alpha\tsd_alpha\terr_delta\terr_delta_sd\terr_alpha\terr_alpha_sd\traw\tunique\tinliers\taz_span\trot_fraction\tsecond_inl\tcells\ttwin_dropped\tsonar_conclusive\tsonar_viol\t"
                 "truth_inl\ttruth_rms_mrad\tinl_on_board\n",
                 f);
    for (std::size_t i = 0; i < sts.size(); ++i)
      for (std::size_t j = i + 1; j < sts.size(); ++j) {
        const WinStation& A = sts[i];
        const WinStation& B = sts[j];
        const StationRec& ra = v.masked ? A.masked : A.cs.rec;
        const StationRec& rb = v.masked ? B.masked : B.cs.rec;
        if (ra.kf.empty() || rb.kf.empty()) continue;
        const PairMatch pm = match_pair(ra, rb, p, &sc, false, 0, 0, 0);
        twin::TruthRow ta, tb;
        ta.x = A.win.x;
        ta.y = A.win.y;
        ta.yaw = A.win.yaw_deg * kPi / 180.0;
        tb.x = B.win.x;
        tb.y = B.win.y;
        tb.yaw = B.win.yaw_deg * kPi / 180.0;
        const twin::TruePair tp = twin::true_pair(ta, tb, p.sweep.head_ahead_m);
        const double sd_xy_pair_mm = std::hypot(A.win.sd_xy_mm, B.win.sd_xy_mm);
        const double sd_delta_true = std::hypot(A.win.sd_yaw_deg, B.win.sd_yaw_deg);
        const double sd_alpha_true = tp.cam_len > 1e-4 ? std::min(180.0, std::hypot(deg(std::atan2(sd_xy_pair_mm * 1e-3, tp.cam_len)), sd_delta_true)) : 180.0;
        const bool same_rec = A.win.rec == B.win.rec;
        const char* kind = (tp.cam_len < 0.012 && std::fabs(deg(tp.delta)) < 0.8) ? "null" : (same_rec ? "same_rec" : "cross_rec");
        const bool tr = pm.tv.translation;
        const char* verdict = !pm.ok ? "refused" : (tr ? "full" : "heading");
        const double nan = std::nan("");
        double ed = nan, eds = nan, ea = nan, eas = nan;
        if (pm.tv.n_inliers > 0) {
          ed = deg(twin::wrap_pi(pm.tv.delta - tp.delta));
          eds = ed / deg(pm.tv.sd_delta);
          if (tr) {
            ea = deg(twin::wrap_pi(pm.tv.alpha - tp.cam_alpha));
            eas = ea / deg(pm.tv.sd_alpha);
          }
        }
        // matches the TRUE placement explains, and how many inliers sit on the board's or the tag's area
        int tn = 0, on_board = 0, n_in = 0;
        double ss = 0;
        for (std::size_t q = 0; q < pm.pix.size(); ++q) {
          const PixelMatch& px = pm.pix[q];
          const PairMatch::Origin& o = pm.origin[q];
          const KeyframeFeat& ka = ra.kf[static_cast<std::size_t>(o.ka)];
          const KeyframeFeat& kb = rb.kf[static_cast<std::size_t>(o.kb)];
          geom::RayMatch m;
          m.a = keyframe_ray(p, scaled_cam(p, px.wa, px.ha), ka, px.ua, px.va);
          m.b = keyframe_ray(p, scaled_cam(p, px.wb, px.hb), kb, px.ub, px.vb);
          const geom::detail::Eval e = geom::detail::eval(m, tp.delta, tp.cam_alpha);
          if (std::fabs(e.d) < p.two_view.inlier_rad && e.depth_a > 0 && e.depth_b > 0) {
            ++tn;
            ss += e.d * e.d;
          }
          if (q < pm.tv.inlier.size() && pm.tv.inlier[q]) {
            ++n_in;
            const KfMarks& ma = A.marks[static_cast<std::size_t>(o.ka)];
            const KfMarks& mb = B.marks[static_cast<std::size_t>(o.kb)];
            if (in_poly(ma.board, px.ua, px.va, 24.0) || in_poly(ma.tag, px.ua, px.va, 24.0) || in_poly(mb.board, px.ub, px.vb, 24.0) || in_poly(mb.tag, px.ub, px.vb, 24.0)) ++on_board;
          }
        }
        std::string why = pm.ok ? (pm.tv.rotation_only ? "rotation_only" : pm.tv.heading_only ? "heading_only" : pm.tv.translation ? "" : "direction_unclaimed") : pm.why;
        if (f != nullptr)
          std::fprintf(f,
                       "%s-%s\twin%d\twin%d\t%s\t%s\t%s\t%s\t%s\t%d\t%d\t%.2f\t%.1f\t%.3f\t%.3f\t%.3f\t%.2f\t%.1f\t%.0f\t%s\t%s\t%.2f\t%.2f\t%.1f\t%.1f\t%.2f\t%.2f\t%.1f\t%.1f\t"
                       "%d\t%d\t%d\t%.1f\t%.2f\t%d\t%d\t%d\t%d\t%.3f\t%d\t%.2f\t%d\n",
                       v.name, v.mount, A.win.id, B.win.id, kind, A.win.rec.c_str(), B.win.rec.c_str(), A.win.src.c_str(), B.win.src.c_str(), A.nkf(), B.nkf(), deg(tp.delta), deg(tp.cam_alpha),
                       tp.cam_len, tp.dx, tp.dy, sd_delta_true, sd_alpha_true, sd_xy_pair_mm, verdict, why.c_str(), pm.tv.n_inliers > 0 ? deg(pm.tv.delta) : nan, deg(pm.tv.sd_delta),
                       tr ? deg(pm.tv.alpha) : nan, tr ? deg(pm.tv.sd_alpha) : nan, ed, eds, ea, eas, pm.raw_matches, pm.unique_matches, pm.tv.n_inliers, pm.tv.az_span_deg,
                       pm.tv.rot_fraction, pm.tv.second_inliers, pm.inlier_cells, pm.twin_dropped, pm.sweep.conclusive ? 1 : 0, pm.sweep.violation, tn, tn > 0 ? 1000.0 * std::sqrt(ss / tn) : 0.0,
                       n_in > 0 ? static_cast<int>(std::lround(100.0 * on_board / n_in)) : -1);
        if (!pic_dir.empty() && v.masked == (draw_mask == "masked") && std::string(v.mount) == draw_mount) {
          for (const std::pair<int, int>& d : draws)
            if (d.first == A.win.id && d.second == B.win.id) {
              make_dirs(pic_dir);
              for (int rank = 0; rank < 2; ++rank) {
                char nm[200];
                std::snprintf(nm, sizeof nm, "%s/pair-w%d-w%d-%s-%s-%s-k%d.png", pic_dir.c_str(), A.win.id, B.win.id, v.name, v.mount, pm.ok ? (tr ? "ACCEPT-full" : "ACCEPT-heading") : "refused", rank);
                draw_match(dec, A, B, p, pm, nm, v.masked, rank);
              }
            }
        }
      }
    if (f != nullptr) std::fclose(f);
  }
  return 0;
}
