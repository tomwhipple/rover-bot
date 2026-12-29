// pi/slam/home_service.hpp: the home marker detector and the home fix (home_marker.hpp, home_fix.hpp) as a stage of roverslam, for maps whose origin is
// the home marker (rover-bot#149 step 2, docs/2026-12-09-home-fix.md). It lives on rs-map, beside the camera's floor, and never touches rs-core's
// frame pipeline.
//
//   frame thread   decides by time which frames are for the detector (due(): at most `rate_hz` a second, spaced so that the detector's own measured cost
//                  stays under `duty` of the time, and NEVER on a frame the pipeline is late on: the caller says so) and hands the JPEG to rs-map in the
//                  floor ring (slam_app.hpp, FloorJpegSlot::kHome). No allocation, no lock, no wait.
//   rs-map         FloorFeed::feed decodes it (the same half-size RGB decode as the floor follower's, once) and offer()s the picture here: a single slot,
//                  a frame offered while the slot is full is skipped and counted. The detector runs when the frame's POSE comes (MapObserver::on_pose),
//                  because it needs the head's pan at the frame's time (the States before it have come by then) and the finds need the pose.
//   the fixer      home_fix.hpp: agreement, the gate, the held fix. When it asks, the map worker moves the map frame (map_service.hpp) and this class
//                  posts a PoseFix to the filter (fix_slot.hpp: the covariance falls; the filter's own pose is never moved, the map frame carries the move).
//
// Files. While a run is recorded (run_recording.hpp tells us the directory) a row per find goes to <run>/home.csv and a row per fix to
// <run>/home-fixes.csv; the counters go to run.txt (home_*).
#ifndef ROVER_SLAM_HOME_SERVICE_HPP
#define ROVER_SLAM_HOME_SERVICE_HPP

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "camera_model.hpp"
#include "fix_slot.hpp"
#include "floor_feed.hpp"
#include "frame_origin.hpp"
#include "home_fix.hpp"
#include "home_marker.hpp"
#include "map_service.hpp"
#include "run_observer.hpp"
#include "rec_publish.hpp"
#include "slam_config.hpp"

namespace rover {
namespace slam {

struct HomeServiceConfig {
  HomeFixConfig fix;
  HomeMarkerParams marker;
  CameraConfig camera;
  double pan_sign = 1.0;
  std::int64_t pan_lag_ns = 48000000;
  double rate_hz = 3.0;   // at most this many frames a second go to the detector
  double duty = 0.15;     // and the detector's mean cost is held under this share of the time (spacing >= cost / duty)
};

using HomeKv = std::vector<std::pair<std::string, std::string>>;

class HomeService : public MapObserver, public HomePicture, public RunExtras {
 public:
  HomeService(const HomeServiceConfig& cfg, FixSlot* slot)
      : cfg_(cfg), slot_(slot), fixer_(cfg.fix), det_(new HomeMarkerDetector(cfg.marker)), rgb_(static_cast<std::size_t>(kHomeMaxW) * kHomeMaxH * 3) {
    fixer_.set_row_sinks([this](const HomeFindRow& r) { write_find(r); }, [this](const HomeFixRow& r) { write_fix(r); });
  }
  ~HomeService() override { close_files(); }
  HomeService(const HomeService&) = delete;
  HomeService& operator=(const HomeService&) = delete;

  void set_clock(MapClockFn c) { clock_ = c; }
  const HomeServiceConfig& config() const { return cfg_; }
  // The start window (home_fix.hpp open_start, rover-bot#198): before the threads start.
  void open_start(double window_s) { fixer_.open_start(window_s); }
  // Whether the fix applied was the start window's (rs-map's thread: the applied sink's).
  bool start_fix_applied() const { return fixer_.start_fix_applied(); }

  // ---- the frame thread ----
  // Is this frame for the detector? `late`: the pipeline is behind (the caller's test): never then, and counted.
  bool due(std::int64_t t_ns, bool late) {
    const std::int64_t period = static_cast<std::int64_t>(1e9 / std::max(cfg_.rate_hz, 0.01));
    const std::int64_t cost = cost_ema_ns_.load(std::memory_order_relaxed);
    const std::int64_t spacing = std::max(period, static_cast<std::int64_t>(static_cast<double>(cost) / std::max(cfg_.duty, 0.01)));
    if (have_due_ && t_ns - last_due_ < spacing) return false;
    if (late) {
      skipped_late_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
    have_due_ = true;
    last_due_ = t_ns;
    offered_.fetch_add(1, std::memory_order_relaxed);
    return true;
  }

  // ---- rs-map: the decoded picture (FloorFeed) ----
  void offer(std::int64_t t_ns, const unsigned char* rgb, int w, int h) override {
    if (have_pend_) {  // the last one's pose has not come: the detector is behind
      skipped_busy_.fetch_add(1, std::memory_order_relaxed);
      return;
    }
    if (w <= 0 || h <= 0 || w > kHomeMaxW || h > kHomeMaxH) return;
    std::memcpy(rgb_.data(), rgb, static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 3);
    pend_t_ = t_ns;
    pend_w_ = w;
    pend_h_ = h;
    have_pend_ = true;
  }

  // ---- MapObserver (rs-map) ----
  void on_state(std::int64_t t_ns, bool have_pan, double pan_deg) override {
    if (!have_pan) return;
    pans_[pan_head_] = {t_ns, pan_deg};
    pan_head_ = (pan_head_ + 1) % kPans;
    if (pan_n_ < kPans) ++pan_n_;
  }

  bool on_pose(const PoseIn& p, FrameOrigin* ask) override {
    HomePoseIn hp;
    hp.t_ns = p.t_ns;
    hp.x = p.x;
    hp.y = p.y;
    hp.h = p.heading;
    hp.v = p.v;
    hp.w = p.w;
    hp.var_x = p.var_x;
    hp.var_y = p.var_y;
    hp.var_h = p.var_h;
    fixer_.on_pose(hp);
    last_pose_ = hp;
    if (have_pend_ && p.t_ns >= pend_t_) {
      have_pend_ = false;
      if (p.t_ns - pend_t_ > 100000000) {
        no_pose_.fetch_add(1, std::memory_order_relaxed);
      } else {
        run_detector(hp);
      }
    }
    HomeShift s;
    HomeFixRow row;
    if (!fixer_.poll(hp, &s, &row)) return false;
    asked_ = s;
    asked_row_ = row;
    ask->on = true;
    ask->x = s.tx;
    ask->y = s.ty;
    ask->heading = s.turn;
    return true;
  }

  void on_frame_shifted(const FrameOrigin& total) override {
    // The move of the pose, in the filter's own axes: what the filter's covariance is told (a consider update; its mean is never moved).
    double x = last_pose_.x, y = last_pose_.y, h = last_pose_.h;
    asked_.apply(&x, &y, &h);
    const double dxm = x - last_pose_.x, dym = y - last_pose_.y;
    const double th = total.heading - asked_.turn;  // the filter frame's heading in the map before the shift
    const double c = std::cos(th), s = std::sin(th);
    PoseFix f;
    f.n = 0;
    const double var = asked_row_.sigma_m * asked_row_.sigma_m;
    f.rows[f.n].ax = 1;
    f.rows[f.n].innov = c * dxm + s * dym;
    f.rows[f.n].var = var;
    ++f.n;
    f.rows[f.n].ay = 1;
    f.rows[f.n].innov = -s * dxm + c * dym;
    f.rows[f.n].var = var;
    ++f.n;
    if (asked_row_.heading) {
      f.rows[f.n].ah = 1;
      f.rows[f.n].innov = asked_.turn;
      f.rows[f.n].var = asked_row_.sigma_turn * asked_row_.sigma_turn;
      ++f.n;
    }
    // A LOST pose is found again by it (rover-bot#46): the fix measured where the rover is against the triangle, so if the rows leave the pose LOST
    // (the heading was not measured: its sd stays past the hard limit) the sds are brought to what a position fix and a heading unmeasured are
    // worth: twice the fix's sigma (0.1 m at least) and 0.3 rad, which is UNCERTAIN, not LOST.
    f.lost_floor_sd_pos_m = std::max(2.0 * asked_row_.sigma_m, 0.1);
    f.lost_floor_sd_head_rad = 0.3;
    if (slot_ != nullptr && cfg_.fix.act) slot_->post(f);
    fixer_.on_applied();
    if (cfg_.fix.act) {  // (what MapStatus says of the home fixes on this map: another thread reads it, so it is kept under the lock)
      std::lock_guard<std::mutex> g(mu_);
      ++applied_.n;
      applied_.boot_ns = clock_ != nullptr ? clock_() : 0;
      applied_.shift_m = std::sqrt(dxm * dxm + dym * dym);
    }
    if (applied_sink_ && cfg_.fix.act) applied_sink_();
    snapshot();
    std::fprintf(stderr, "roverslam: home fix: the map frame moved by (%.3f, %.3f) m, the pose %.3f m, turn %.1f deg%s (%d finds agree, sigma %.3f m, gate %.2f m%s); the map is not redrawn\n", dxm, dym,
                 asked_row_.err_m, asked_.turn * 180.0 / 3.14159265358979323846, asked_row_.heading ? "" : " (position only)", asked_row_.n_finds, asked_row_.sigma_m, asked_row_.gate_m,
                 asked_row_.start ? ", the start's: not held to it" : "");
  }

  void on_frame_changed() override { fixer_.frame_changed(); }

  ShiftDetail shift_detail() const override {
    ShiftDetail d;
    d.sigma_m = asked_row_.sigma_m;
    d.sigma_turn = asked_row_.sigma_turn;
    d.heading = asked_row_.heading;
    return d;
  }

  // Go home (rover-bot#149): told, on rs-map, each time the finds agree on where the triangle is (before the fix's gate).
  void set_sighting_sink(std::function<void(const HomeSighting&)> sink) { fixer_.set_sighting_sink(std::move(sink)); }
  void set_glimpse_sink(std::function<void(const HomeSighting&)> sink) { fixer_.set_glimpse_sink(std::move(sink)); }

  // The fixes applied to this map's frame since the process began (a map is a process): how many, when the last was (the boot clock; 0 with
  // none) and how far it moved the pose, in metres. Any thread.
  struct Applied {
    std::uint64_t n = 0;
    std::int64_t boot_ns = 0;
    double shift_m = 0;
  };
  Applied applied() const {
    std::lock_guard<std::mutex> g(mu_);
    return applied_;
  }
  // Told, on rs-map, each time a fix was applied to the map frame (the pose is then measured against the triangle: a continued map's
  // "unverified" ends, rover-bot#46). Not told in watch mode (nothing is applied).
  void set_applied_sink(std::function<void()> sink) { applied_sink_ = std::move(sink); }

  // ---- the run's files and counters (rs-map; RunExtras) ----
  HomeKv extras_begin(const std::string& dir) override {
    run_begin(dir);
    char b[160];
    std::snprintf(b, sizeof b, "%s, %.1f frames a second at most, N %d in %.2f s, gate cap %.2f m", cfg_.fix.act ? "fix" : "watch", cfg_.rate_hz, cfg_.fix.min_finds,
                  cfg_.fix.window_s, cfg_.fix.gate_cap_m);
    return HomeKv{{"home_marker", "1"}, {"home_fix", b}};
  }
  HomeKv extras_end() override { return run_end(); }
  void run_begin(const std::string& dir) {
    close_files();
    run_start_ = totals();
    if (dir.empty()) return;
    finds_f_ = rec::tee_open(dir + "/home.csv", rec::kHome, rec::run_id_of(dir));  // (also published: rec_publish.hpp)
    if (finds_f_ != nullptr)
      std::fputs("t_ns,fwd_m,left_m,range_m,sigma_m,point_deg,pose_x_m,pose_y_m,pose_h_deg,tri_x_m,tri_y_m,implied_err_m,speed_mps,turn_dps,sharp,fix_id,applied,note\n", finds_f_);
    fixes_f_ = rec::tee_open(dir + "/home-fixes.csv", rec::kHomeFixes, rec::run_id_of(dir));
    if (fixes_f_ != nullptr)
      std::fputs("fix_id,t_ns,t_applied_ns,err_m,gate_m,dx_m,dy_m,turn_deg,sigma_m,sigma_turn_deg,sd_pos_m,d_since_m,n_finds,n_point,heading,applied\n", fixes_f_);
  }
  // The run ends: the finds still waiting are written, the files closed. Returns the run's counters for run.txt.
  HomeKv run_end() {
    fixer_.flush();
    snapshot();
    const HomeKv kv = counters(&run_start_);
    close_files();
    return kv;
  }

  // The counters, all of them: key = value (a run's with `since`, else the whole of this process).
  struct Totals {
    std::uint64_t offered = 0, skipped_late = 0, skipped_busy = 0, no_pose = 0, no_pan = 0, runs = 0, found = 0;
    std::int64_t detect_ns = 0, detect_ns_max = 0;
    HomeFixStats fix;
  };
  Totals totals() const {
    Totals t;
    t.offered = offered_.load(std::memory_order_relaxed);
    t.skipped_late = skipped_late_.load(std::memory_order_relaxed);
    t.skipped_busy = skipped_busy_.load(std::memory_order_relaxed);
    t.no_pose = no_pose_.load(std::memory_order_relaxed);
    t.no_pan = no_pan_.load(std::memory_order_relaxed);
    t.runs = runs_.load(std::memory_order_relaxed);
    t.found = found_.load(std::memory_order_relaxed);
    t.detect_ns = detect_ns_.load(std::memory_order_relaxed);
    t.detect_ns_max = detect_ns_max_.load(std::memory_order_relaxed);
    std::lock_guard<std::mutex> g(mu_);
    t.fix = snap_;
    return t;
  }
  HomeKv counters(const Totals* since = nullptr) const {
    const Totals t = totals();
    Totals z;
    const Totals& s = since != nullptr ? *since : z;
    const auto n = [](std::uint64_t v) { return std::to_string(v); };
    HomeKv kv;
    kv.emplace_back("home_frames_offered", n(t.offered - s.offered));
    kv.emplace_back("home_frames_skipped_late", n(t.skipped_late - s.skipped_late));
    kv.emplace_back("home_frames_skipped_busy", n(t.skipped_busy - s.skipped_busy));
    kv.emplace_back("home_frames_skipped_no_pose", n(t.no_pose - s.no_pose));
    kv.emplace_back("home_frames_skipped_no_pan", n(t.no_pan - s.no_pan));
    const std::uint64_t runs = t.runs - s.runs;
    kv.emplace_back("home_detector_runs", n(runs));
    char b[48];
    std::snprintf(b, sizeof b, "%.3f", runs > 0 ? static_cast<double>(t.detect_ns - s.detect_ns) * 1e-6 / static_cast<double>(runs) : 0.0);
    kv.emplace_back("home_detector_ms_mean", b);
    std::snprintf(b, sizeof b, "%.3f", static_cast<double>(t.detect_ns_max) * 1e-6);
    kv.emplace_back("home_detector_ms_max_process", b);
    kv.emplace_back("home_finds", n(t.fix.finds - s.fix.finds));
    kv.emplace_back("home_finds_blurred", n(t.fix.blurred - s.fix.blurred));
    kv.emplace_back("home_fixes_applied", n(t.fix.fixes_applied - s.fix.fixes_applied));
    kv.emplace_back("home_fixes_replaced", n(t.fix.fixes_replaced - s.fix.fixes_replaced));
    kv.emplace_back("home_fixes_shadow", n(t.fix.fixes_shadow - s.fix.fixes_shadow));
    kv.emplace_back("home_fixes_dropped", n(t.fix.fixes_dropped - s.fix.fixes_dropped));
    kv.emplace_back("home_refused: outside the gate", n(t.fix.refused_gate - s.fix.refused_gate));
    kv.emplace_back("home_refused: finds disagree", n(t.fix.refused_disagree - s.fix.refused_disagree));
    kv.emplace_back("home_refused: agrees, no move", n(t.fix.too_small - s.fix.too_small));
    kv.emplace_back("home_heading_applied", n(t.fix.heading_applied - s.fix.heading_applied));
    kv.emplace_back("home_heading_refused: outside its gate", n(t.fix.heading_refused - s.fix.heading_refused));
    std::snprintf(b, sizeof b, "%.1f", (t.fix.applied_err_sum_m - s.fix.applied_err_sum_m) * 1000.0);
    kv.emplace_back("home_correction_mm_total", b);
    std::snprintf(b, sizeof b, "%.1f", t.fix.last_err_m * 1000.0);
    kv.emplace_back("home_last_correction_mm", b);
    return kv;
  }

 private:
  static constexpr int kPans = 64;

  bool pan_at(std::int64_t t, double* deg) const {
    // The newest States are the ones in the ring's last slots; find the two around t.
    double t0 = 0, p0 = 0;
    bool have0 = false;
    for (int k = 0; k < pan_n_; ++k) {  // oldest to newest
      const auto& e = pans_[(pan_head_ - pan_n_ + k + kPans * 2) % kPans];
      if (e.first <= t) {
        t0 = static_cast<double>(e.first);
        p0 = e.second;
        have0 = true;
      } else {
        if (!have0) return false;
        const double span = static_cast<double>(e.first) - t0;
        const double f = span > 0 ? (static_cast<double>(t) - t0) / span : 0.0;
        *deg = p0 + (e.second - p0) * f;
        return true;
      }
    }
    if (!have0 || static_cast<double>(t) - t0 > 150e6) return false;
    *deg = p0;
    return true;
  }

  void run_detector(const HomePoseIn& hp) {
    double pan_deg = 0;
    if (!pan_at(pend_t_ - cfg_.pan_lag_ns, &pan_deg)) {
      no_pan_.fetch_add(1, std::memory_order_relaxed);
      return;
    }
    if (!cam_ || cam_w_ != pend_w_ || cam_h_ != pend_h_) {
      cam_.reset(new CameraModel(cfg_.camera, pend_w_, pend_h_));
      cam_w_ = pend_w_;
      cam_h_ = pend_h_;
    }
    const std::int64_t t0 = clock_ != nullptr ? clock_() : 0;
    HomeMarkerResult res;
    det_->detect(rgb_.data(), pend_w_, pend_h_, *cam_, cfg_.pan_sign * deg_to_rad(pan_deg), &res);
    const std::int64_t dt = clock_ != nullptr ? clock_() - t0 : 0;
    runs_.fetch_add(1, std::memory_order_relaxed);
    detect_ns_.fetch_add(dt, std::memory_order_relaxed);
    if (dt > detect_ns_max_.load(std::memory_order_relaxed)) detect_ns_max_.store(dt, std::memory_order_relaxed);
    const std::int64_t c = cost_ema_ns_.load(std::memory_order_relaxed);
    cost_ema_ns_.store(c == 0 ? dt : c + (dt - c) / 8, std::memory_order_relaxed);
    if (res.found) {
      found_.fetch_add(1, std::memory_order_relaxed);
      fixer_.on_find(hp, res);
      if (!start_no_point_said_ && fixer_.stats().start_no_point > 0) {
        start_no_point_said_ = true;
        std::fprintf(stderr, "roverslam: home fix: the marker is seen at the start, but not which way its point lies (the centre line is not read): it does not place the rover on the map by itself, the usual gate holds\n");
      }
    }
    snapshot();
  }

  void snapshot() {
    std::lock_guard<std::mutex> g(mu_);
    snap_ = fixer_.stats();
  }

  void write_find(const HomeFindRow& r) {
    if (finds_f_ == nullptr) return;
    std::fprintf(finds_f_, "%lld,%.4f,%.4f,%.3f,%.3f,", static_cast<long long>(r.t_ns), r.fwd_m, r.left_m, r.range_m, r.sigma_m);
    if (r.point_known) std::fprintf(finds_f_, "%.2f,", r.point_rad * 180.0 / 3.14159265358979323846);
    else std::fputc(',', finds_f_);
    std::fprintf(finds_f_, "%.4f,%.4f,%.3f,%.4f,%.4f,%.4f,%.3f,%.1f,%d,%u,%d,%s\n", r.pose_x, r.pose_y, r.pose_h * 180.0 / 3.14159265358979323846, r.tri_x, r.tri_y,
                 r.implied_err_m, r.speed_mps, r.turn_rad_s * 180.0 / 3.14159265358979323846, r.sharp ? 1 : 0, r.fix_id, r.applied ? 1 : 0, r.note);
    std::fflush(finds_f_);
  }
  void write_fix(const HomeFixRow& r) {
    if (fixes_f_ == nullptr) return;
    std::fprintf(fixes_f_, "%u,%lld,%lld,%.4f,%.4f,%.4f,%.4f,%.3f,%.4f,%.3f,%.4f,%.2f,%d,%d,%d,%d\n", r.id, static_cast<long long>(r.t_ns), static_cast<long long>(r.t_applied_ns),
                 r.err_m, r.gate_m, r.dx, r.dy, r.dturn * 180.0 / 3.14159265358979323846, r.sigma_m, r.sigma_turn * 180.0 / 3.14159265358979323846, r.sd_pos, r.d_since,
                 r.n_finds, r.n_point, r.heading ? 1 : 0, r.applied ? 1 : 0);
    std::fflush(fixes_f_);
  }
  void close_files() {
    if (finds_f_ != nullptr) std::fclose(finds_f_);
    if (fixes_f_ != nullptr) std::fclose(fixes_f_);
    finds_f_ = fixes_f_ = nullptr;
  }

  HomeServiceConfig cfg_;
  FixSlot* slot_;
  HomeFixer fixer_;
  std::unique_ptr<HomeMarkerDetector> det_;
  std::vector<unsigned char> rgb_;
  std::unique_ptr<CameraModel> cam_;
  int cam_w_ = 0, cam_h_ = 0;
  MapClockFn clock_ = nullptr;
  // the frame thread's
  bool have_due_ = false;
  std::int64_t last_due_ = 0;
  // rs-map's
  bool have_pend_ = false;
  std::int64_t pend_t_ = 0;
  int pend_w_ = 0, pend_h_ = 0;
  std::pair<std::int64_t, double> pans_[kPans];
  int pan_head_ = 0, pan_n_ = 0;
  HomePoseIn last_pose_;
  HomeShift asked_;
  HomeFixRow asked_row_;
  std::function<void()> applied_sink_;
  bool start_no_point_said_ = false;  // (once a process: the start window is the process's)
  std::FILE* finds_f_ = nullptr;
  std::FILE* fixes_f_ = nullptr;
  Totals run_start_;
  mutable std::mutex mu_;
  HomeFixStats snap_;
  Applied applied_;
  std::atomic<std::int64_t> cost_ema_ns_{0}, detect_ns_{0}, detect_ns_max_{0};
  std::atomic<std::uint64_t> offered_{0}, skipped_late_{0}, skipped_busy_{0}, no_pose_{0}, no_pan_{0}, runs_{0}, found_{0};
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_HOME_SERVICE_HPP
