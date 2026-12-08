// pi/slam/live_correction.hpp: the corrector (corrector.hpp) as a live stage of roverslam, on rs-map at each station, and what
// it needs around it. Nothing here runs on rs-core or on the camera's per-frame path; it allocates (a station is a stop of seconds).
//
// FRAMES. The filter's frame O is where the filter started (the saved map's last pose with --continue-map, else the identity), and
// the ODOMETRY FRAME of the corrector is O o filter: continuous, never corrected. The MAP FRAME is C o (that): the correction C
// is the identity until the first loop closes. The map worker feeds the station detector in the odometry frame and the mapper,
// the explorer and the pose message in the map frame (SharedFrame carries C o O to the bus thread).
//
// A STATION (add_station). Its keyframes' features and sweep go into a StationRec; the corrector matches it against the stations
// near it and the ones that look alike, solves the graph and says which stations moved. When one moved by more than redraw_move_m
// (or redraw_turn_rad) the grid is REDRAWN (redraw): a fresh mapper of the live one's configuration is given every station's stored
// sweep at the station's corrected pose, and the live mapper adopts its tiles (Mapper::adopt_redraw). What the live mapper had drawn
// between the stations (the legs, with the head forward) and the camera layer's marks are not kept per station and are lost in a
// redraw: that is the price of drawing from the sweeps, and the twin's scores say what it costs.
#ifndef ROVER_SLAM_LIVE_CORRECTION_HPP
#define ROVER_SLAM_LIVE_CORRECTION_HPP

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "corrector.hpp"
#include "frame_origin.hpp"
#include "map_dir.hpp"
#include "mapper.hpp"
#include "shared_frame.hpp"

namespace rover {
namespace slam {

struct LiveCorrectionConfig {
  bool enabled = false;
  CorrectorConfig corr;
  double redraw_move_m = 0.05;     // a correction that moves no station by more than this (and no heading by redraw_turn_rad) changes C only
  double redraw_turn_rad = 0.035;
  // false: the grid is never redrawn from the stations' sweeps (only C moves). The redraw is of the SONAR's arcs; with no range sensor the stations
  // have none, and a redraw from them replaced the camera-built map by an empty one (the twin: coverage 40 % -> 0 %, "explored: no frontier left"
  // after one correction). main.cpp sets it false with slam_range_sensor = none.
  bool redraw = true;
  // A CSV of every station and every candidate pair with what the matcher and the gate said (docs/2026-12-08-pose-corrections.md, "the trace"); "" = none.
  std::string trace_path;
};


class LiveCorrector {
 public:
  LiveCorrector(const LiveCorrectionConfig& cfg, const MapConfig& map_cfg) : cfg_(cfg), map_cfg_(map_cfg), corr_(cfg.corr) {
    map_cfg_.floor.enabled = false;  // the redraw is of the sonar's sweeps
    if (!cfg_.trace_path.empty()) {
      trace_ = std::fopen(cfg_.trace_path.c_str(), "w");
      if (trace_ != nullptr)
        std::fputs("kind,station,other,t_ns,t_other_ns,x,y,h,cov_x,cov_y,cov_h,rel_x,rel_y,rel_h,ok,why,delta,sd_delta,alpha,sd_alpha,translation,heading_only,"
                   "rotation_only,inliers,matches,cells,second,kf_pairs,az_span,rot_fraction,sweep_conclusive,sweep_veto,fix,fix_why,head_dev,nis\n",
                   trace_);
    }
  }
  ~LiveCorrector() {
    if (trace_ != nullptr) std::fclose(trace_);
  }
  LiveCorrector(const LiveCorrector&) = delete;
  LiveCorrector& operator=(const LiveCorrector&) = delete;

  struct Result {
    CorrectionReport rep;
    bool redraw = false;  // some station moved by enough that the grid has to be redrawn
    int node = -1;
  };

  // `st` as the detector made it (odometry frame), its keyframes' features (may be none: the station is a node of the chain and nothing more).
  Result add_station(const Station& st, std::vector<KeyframeFeat>&& kfs) {
    StationRec rec;
    rec.id = st.id;
    rec.x = st.x;
    rec.y = st.y;
    rec.heading = st.heading;
    for (int k = 0; k < 9; ++k) rec.cov[k] = st.cov[k];
    rec.kf = std::move(kfs);
    rec.sweep.build(st, cfg_.corr.match.sweep);
    rec.finish(cfg_.corr.match.screen_features);
    double leg[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    if (have_prev_) leg_cov_between(prev_, st, leg);
    Result r;
    r.rep = corr_.add_station(std::move(rec), Pose2{st.x, st.y, st.heading}, have_prev_ ? leg : nullptr);
    r.node = r.rep.node;
    stations_.emplace_back(new Station(st));
    if (trace_ != nullptr) write_trace(st, r);
    prev_ = st;
    have_prev_ = true;
    r.redraw = cfg_.redraw && r.rep.solved &&!r.rep.moved.empty() && (r.rep.max_move_m >= cfg_.redraw_move_m || r.rep.max_turn_rad >= cfg_.redraw_turn_rad);
    ++stats_.stations;
    if (r.rep.solved) ++stats_.solves;
    stats_.edges += static_cast<std::uint64_t>(r.rep.edges_added);
    stats_.rejected += static_cast<std::uint64_t>(r.rep.edges_rejected);
    stats_.agree_refused += static_cast<std::uint64_t>(r.rep.agree_refused);
    stats_.candidates += static_cast<std::uint64_t>(r.rep.candidates);
    stats_.matched += static_cast<std::uint64_t>(r.rep.matched);
    stats_.pair_refused += static_cast<std::uint64_t>(r.rep.refused);
    for (const PairLog& p : r.rep.pairs) {
      if (!p.ok || !cfg_.corr.fix.enabled) continue;
      ++stats_.fix_offered;
      if (p.fix != 0) {
        ++stats_.fix_passed;
        continue;
      }
      const char* why = p.fix_why[0] != '\0' ? p.fix_why : "other";
      for (int k = 0; k < Stats::kReasons; ++k) {
        if (stats_.reason[k] == nullptr) stats_.reason[k] = why;
        if (stats_.reason[k] == why || std::strcmp(stats_.reason[k], why) == 0) {
          ++stats_.reason_n[k];
          break;
        }
      }
    }
    if (r.rep.have_fix) ++stats_.fix_posted;
    return r;
  }

  // The grid redrawn from every station's sweep at its graph pose, adopted by `live`. False when it did not fit.
  bool redraw(Mapper* live) {
    MapConfig fresh_cfg = map_cfg_;
    fresh_cfg.surface_layers = false;  // the redraw is of the occupancy grid; the surface and stuck layers are not redrawn
    std::unique_ptr<Mapper> fresh(new Mapper(fresh_cfg));
    constexpr std::int64_t kGap = 200000000000LL;  // 200 s between stations: the mapper never joins two
    for (std::size_t k = 0; k < stations_.size(); ++k) {
      const Station& s = *stations_[k];
      if (s.n_sweep == 0) continue;
      const Pose2 p = corr_.map_pose_of(static_cast<int>(k));
      const std::int64_t base = static_cast<std::int64_t>(k + 1) * kGap, t0 = s.sweep[0].t_ns;
      PoseIn pi;
      pi.valid = true;
      pi.x = p.x;
      pi.y = p.y;
      pi.heading = p.h;
      for (int c = 0; c < 9; ++c) pi.cov[c] = s.cov[c];
      pi.var_x = s.cov[0];
      pi.var_y = s.cov[4];
      pi.var_h = s.cov[8];
      pi.t_ns = base - 10000000;
      fresh->on_pose(pi);
      for (std::uint32_t i = 0; i < s.n_sweep; ++i) {
        const SweepSample& q = s.sweep[i];
        const std::int64_t t = base + (q.t_ns - t0);
        fresh->on_state(t, true, static_cast<double>(q.pan_deg), q.range_cm >= 0, static_cast<double>(q.range_cm));
        pi.t_ns = t + 1000000;
        fresh->on_pose(pi);
      }
      pi.t_ns += 400000000;
      fresh->on_pose(pi);
    }
    fresh->finish();
    ++stats_.redraws;
    return live->adopt_redraw(*fresh);
  }

  const LiveCorrectionConfig& config() const { return cfg_; }
  const Corrector& corrector() const { return corr_; }
  Pose2 correction() const { return corr_.correction(); }
  std::size_t size() const { return corr_.size(); }
  const Station& station(std::size_t i) const { return *stations_[i]; }

  struct Stats {
    std::uint64_t stations = 0, solves = 0, edges = 0, rejected = 0, agree_refused = 0, candidates = 0, matched = 0, pair_refused = 0, redraws = 0;
    // The fix gate (corrector.hpp FixGateConfig): accepted pairs that reached it, those that passed, the fixes posted to the filter, and the reasons
    // the others were refused (a static string each, counted: the trace and the run report say them).
    std::uint64_t fix_offered = 0, fix_passed = 0, fix_posted = 0;
    static constexpr int kReasons = 12;
    const char* reason[kReasons] = {};
    std::uint64_t reason_n[kReasons] = {};
  };
  const Stats& stats() const { return stats_; }

  // The saved map's graph back (the keeper's start): every station with its features and sweep, the corrected poses as the odometry
  // frame (the filter of this run starts at the saved map's last pose, so the saved stations are where the map has them: the
  // correction starts at the identity), the legs' covariances and the match edges. False when a station object or a keyframe is
  // missing: the run then has no corrections for this map. `dir` is the map's directory.
  bool restore(const LoadedMap& lm, const std::string& dir) {
    const RevisionInfo& info = lm.info;
    if (lm.stations.size() != info.stations.size()) return false;
    for (std::size_t k = 0; k < info.stations.size(); ++k) {
      const StationRow& row = info.stations[k];
      const Station& st = *lm.stations[k];
      StationRec rec;
      rec.id = row.id;
      rec.x = row.x;
      rec.y = row.y;
      rec.heading = row.heading;
      for (int c = 0; c < 9; ++c) rec.cov[c] = st.cov[c];
      for (const std::uint32_t kid : row.keyframe_ids) {
        KeyframeRow kr;
        std::int64_t t_boot = 0;
        FeatureSet fs;
        if (!read_keyframe_object(map_dir_detail::object_path(dir, "kf", kid, "rvkf"), &kr, &t_boot, &fs)) return false;
        KeyframeFeat kf;
        kf.pan_rad = kr.pan_deg * 3.14159265358979323846 / 180.0;
        kf.att_valid = kr.att_valid;
        kf.att_pitch_rad = kr.att_pitch_rad;
        kf.att_roll_rad = kr.att_roll_rad;
        kf.width = fs.width;
        kf.height = fs.height;
        kf.pts = fs.points;
        kf.desc = fs.descriptors;
        rec.kf.push_back(std::move(kf));
      }
      rec.sweep.build(st, cfg_.corr.match.sweep);
      rec.finish(cfg_.corr.match.screen_features);
      const Pose2 at{row.x, row.y, row.heading};
      corr_.restore_station(std::move(rec), at, at, k > 0 && row.has_odom ? row.leg_cov : nullptr);
      stations_.emplace_back(new Station(st));
      if (k + 1 == info.stations.size()) {
        prev_ = st;
        prev_.x = row.x;
        prev_.y = row.y;
        prev_.heading = row.heading;
        have_prev_ = true;
      }
    }
    for (const MatchRow& m : info.matches) {
      if (m.i >= corr_.size() || m.j >= corr_.size()) continue;
      corr_.restore_match(static_cast<int>(m.i), static_cast<int>(m.j), m.delta, m.sd_delta, m.has_dir, m.alpha, m.sd_alpha, m.tag);
    }
    return true;
  }

 private:
  void write_trace(const Station& st, const Result& r) {
    const Pose2 mp = corr_.map_pose_of(r.node);
    std::fprintf(trace_, "S,%u,,%lld,,%.5f,%.5f,%.5f,%.6g,%.6g,%.6g,%.5f,%.5f,%.5f,,,,,,,,,,,,,,,,,,,,,,\n", st.id, static_cast<long long>(st.t_end_ns), st.x, st.y,
                 st.heading, st.cov[0], st.cov[4], st.cov[8], mp.x, mp.y, mp.h);
    for (const PairLog& p : r.rep.pairs) {
      const Station& o = *stations_[static_cast<std::size_t>(p.i)];
      std::fprintf(trace_, "P,%u,%u,%lld,%lld,,,,,,,%.4f,%.4f,%.5f,%d,\"%s\",%.5f,%.5f,%.5f,%.5f,%d,%d,%d,%d,%d,%d,%d,%d,%.1f,%.3f,%d,%d,%d,\"%s\",%.5f,%.4f\n", st.id,
                   o.id, static_cast<long long>(st.t_end_ns), static_cast<long long>(o.t_end_ns), p.rel_x, p.rel_y, p.rel_h, p.ok ? 1 : 0, p.why, p.delta, p.sd_delta, p.alpha,
                   p.sd_alpha, p.translation ? 1 : 0, p.heading_only ? 1 : 0, p.rotation_only ? 1 : 0, p.inliers, p.matches, p.cells, p.second_inliers, p.kf_pairs, p.az_span_deg,
                   p.rot_fraction, p.sweep_conclusive ? 1 : 0, p.sweep_veto ? 1 : 0, p.fix, p.fix_why, p.gate_head_dev, p.gate_nis);
    }
    std::fflush(trace_);
  }

  // The covariance of the leg from `a` to `b` in a's frame: the difference of the filter's two covariances, its diagonal (the floors
  // of the corrector are what keep it from being tiny or negative).
  static void leg_cov_between(const Station& a, const Station& b, double* out) {
    const double c = std::cos(a.heading), s = std::sin(a.heading);
    const double R[3][3] = {{c, s, 0}, {-s, c, 0}, {0, 0, 1}};
    double d[3][3], t[3][3], o[3][3];
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) d[i][j] = b.cov[i * 3 + j] - a.cov[i * 3 + j];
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
    for (int i = 0; i < 9; ++i) out[i] = 0;
    for (std::size_t i = 0; i < 3; ++i) out[i * 4] = std::max(o[i][i], 0.0);
  }

  LiveCorrectionConfig cfg_;
  MapConfig map_cfg_;
  Corrector corr_;
  std::vector<std::unique_ptr<Station>> stations_;
  Station prev_;
  bool have_prev_ = false;
  Stats stats_;
  std::FILE* trace_ = nullptr;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_LIVE_CORRECTION_HPP
