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
// (or redraw_turn_rad) the map already drawn follows the stations, in one of two ways:
//   RE-ANCHORED (reanchor, slam_corrections_redraw = reanchor; rover-bot#45, docs/2026-12-15-reanchor-redraw.md): the mapper's ledger
//     (map_ledger.hpp) holds what was drawn between each two stations (an epoch, closed by close_epoch before each station), and every
//     epoch is moved by what its two stations moved since it was drawn, blended along the leg. The legs and the camera's floor go with it.
//   REDRAWN from the sweeps (redraw, slam_corrections_redraw = sweeps): a fresh mapper of the live one's configuration is given every
//     station's stored sweep at the station's corrected pose, and the live mapper adopts its tiles (Mapper::adopt_redraw). What the live
//     mapper had drawn between the stations and the camera layer's marks are lost; with no range sensor it would blank the map, so it is off.
#ifndef ROVER_SLAM_LIVE_CORRECTION_HPP
#define ROVER_SLAM_LIVE_CORRECTION_HPP

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "corrector.hpp"
#include "frame_origin.hpp"
#include "map_dir.hpp"
#include "mapper.hpp"
#include "recording_mount.hpp"
#include "station_mount.hpp"
#include "run_observer.hpp"
#include "rec_publish.hpp"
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
  // true: such a correction RE-ANCHORS the map instead (reanchor(), map_ledger.hpp; rover-bot#45): what the mapper drew between two stations moves with
  // them, the camera's floor and the legs included, and nothing is drawn again from the sweeps. Needs the mapper's ledger (MapConfig::ledger_max_entries);
  // main.cpp sets it from slam_corrections_redraw (reanchor), and gives the mapper the ledger only where the corrector applies.
  bool reanchor = false;
  // A CSV of every station and every candidate pair with what the matcher and the gate said (docs/2026-12-08-pose-corrections.md, "the trace"); "" = none.
  std::string trace_path;
  // false (SHADOW, rover-bot#45): the corrector runs on every station, finds its matches and says in its record what the correction WOULD be; the caller
  // applies nothing (no frame change, no redraw, no filter fix, no rows moved). The keeper reads this flag.
  bool apply = true;
  // The camera's mount of this run (recording_mount.hpp mount_lines; the settings') and the matcher's settings for another (corrector_setup.hpp
  // corrector_for_mount). A saved map's stations taken with another physical head (station_mount.hpp station_mounts; map_dir.hpp
  // same_physical_head) are matched through their own camera (StationRec own_camera, rover-bot#164); those of this run's head through `corr`.
  // Null (or ROVER_MOUNT=conf: slam_app.hpp): every station through `corr`, as before.
  MountLines mount;
  std::function<CorrectorConfig(const MountLines&)> corr_for_mount;
};

constexpr const char* kTraceHeader =
    "kind,station,other,t_ns,t_other_ns,x,y,h,cov_x,cov_y,cov_h,rel_x,rel_y,rel_h,ok,why,delta,sd_delta,alpha,sd_alpha,translation,heading_only,"
    "rotation_only,inliers,matches,cells,second,kf_pairs,az_span,rot_fraction,sweep_conclusive,sweep_veto,fix,fix_why,head_dev,nis,"
    "t_stop_ns,c_x,c_y,c_h,would_move_m,anchored,anchor_chi,new_rejected,home_x,home_y,home_h\n";


class LiveCorrector : public RunExtras {
 public:
  LiveCorrector(const LiveCorrectionConfig& cfg, const MapConfig& map_cfg) : cfg_(cfg), map_cfg_(map_cfg), corr_(cfg.corr) {
    map_cfg_.floor.enabled = false;  // the redraw is of the sonar's sweeps
    map_cfg_.ledger_max_entries = 0;  // (its fresh mapper keeps no ledger)
    if (!cfg_.trace_path.empty()) {
      trace_ = std::fopen(cfg_.trace_path.c_str(), "w");
      if (trace_ != nullptr) std::fputs(kTraceHeader, trace_);
    }
  }
  ~LiveCorrector() override {
    if (trace_ != nullptr) std::fclose(trace_);
    if (run_f_ != nullptr) std::fclose(run_f_);
  }

  // ---- RunExtras (rs-map, with the run): the run's own record, corrections.csv beside odom.csv, and the counters for run.txt ----
  std::vector<std::pair<std::string, std::string>> extras_begin(const std::string& dir) override {
    if (run_f_ != nullptr) std::fclose(run_f_);
    run_f_ = nullptr;
    run_start_ = stats_;
    if (!dir.empty()) {
      run_f_ = rec::tee_open(dir + "/corrections.csv", rec::kCorrections, rec::run_id_of(dir));  // (also published: rec_publish.hpp)
      if (run_f_ != nullptr) std::fputs(kTraceHeader, run_f_);
    }
    return {{"corrections_mode", cfg_.apply ? "on" : "shadow"}};
  }
  std::vector<std::pair<std::string, std::string>> extras_end() override {
    if (run_f_ != nullptr) std::fclose(run_f_);
    run_f_ = nullptr;
    const auto n = [](std::uint64_t v) { return std::to_string(v); };
    const auto f = [](double v) {
      char b[40];
      std::snprintf(b, sizeof b, "%.3f", v);
      return std::string(b);
    };
    const Stats& s = stats_;
    const Stats& z = run_start_;
    std::vector<std::pair<std::string, std::string>> kv;
    kv.emplace_back("corr_stations", n(s.stations - z.stations));
    kv.emplace_back("corr_candidates", n(s.candidates - z.candidates));
    kv.emplace_back("corr_pairs_accepted", n(s.matched - z.matched));
    kv.emplace_back("corr_pairs_refused", n(s.pair_refused - z.pair_refused));
    kv.emplace_back("corr_pairs_repeated_structure", n(s.agree_refused - z.agree_refused));
    kv.emplace_back("corr_edges_added", n(s.edges - z.edges));
    kv.emplace_back("corr_edges_rejected_by_graph", n(s.rejected - z.rejected));
    kv.emplace_back("corr_solves", n(s.solves - z.solves));
    kv.emplace_back("corr_c_changes", n(s.c_changes - z.c_changes));
    kv.emplace_back("corr_would_move_total_m", f(s.would_move_sum_m - z.would_move_sum_m));
    kv.emplace_back("corr_would_move_max_m", f(s.would_move_max_m));
    kv.emplace_back("corr_anchors_used", n(s.anchors_used - z.anchors_used));
    kv.emplace_back("corr_anchors_stale", n(s.anchors_stale - z.anchors_stale));
    kv.emplace_back("corr_anchor_matches_outweighed", n(s.anchor_outweighed - z.anchor_outweighed));
    if (cfg_.reanchor && cfg_.apply) {  // (the re-anchor: only where it can happen, so a shadow run's record is as it was)
      kv.emplace_back("corr_reanchors", n(s.reanchors - z.reanchors));
      kv.emplace_back("corr_reanchor_failures", n(s.reanchor_failures - z.reanchor_failures));
      kv.emplace_back("corr_reanchor_epochs_moved", n(s.reanchor_epochs_moved - z.reanchor_epochs_moved));
      kv.emplace_back("corr_reanchor_cells", n(s.reanchor_cells - z.reanchor_cells));
      kv.emplace_back("corr_reanchor_max_move_m", f(s.reanchor_max_move_m));
    }
    kv.emplace_back("corr_c_now", f(corr_.correction().x) + " " + f(corr_.correction().y) + " " + f(corr_.correction().h));
    return kv;
  }
  bool applying() const { return cfg_.apply; }
  LiveCorrector(const LiveCorrector&) = delete;
  LiveCorrector& operator=(const LiveCorrector&) = delete;

  struct Result {
    CorrectionReport rep;
    bool redraw = false;  // some station moved by enough that the grid has to be redrawn
    int node = -1;
    double would_move_m = 0;  // how far this station's map pose moved by the correction this station made (0 when C did not change)
  };

  // A sighting held past the keeper's patience is not used: counted.
  void note_anchor_stale() { ++stats_.anchors_stale; }

  // `st` as the detector made it (odometry frame), its keyframes' features (may be none: the station is a node of the chain and nothing more).
  // `anchor`: the home marker's sighting held for this station (corrector.hpp HomeAnchor), or null. `home_pose`: the station's pose with the home
  // fix's frame shift on it (the map frame the rover shows when the shift is what moves it), for the record only.
  Result add_station(const Station& st, std::vector<KeyframeFeat>&& kfs, const HomeAnchor* anchor = nullptr, const Pose2* home_pose = nullptr) {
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
    const Pose2 c_before = corr_.correction();
    r.rep = corr_.add_station(std::move(rec), Pose2{st.x, st.y, st.heading}, have_prev_ ? leg : nullptr, anchor);
    r.node = r.rep.node;
    stations_.emplace_back(new Station(st));
    {  // how far the correction would move this station's pose (the one number a shadow run is for), and the anchor's account
      const Pose2 now = corr_.correction();
      const Pose2 a = compose(c_before, Pose2{st.x, st.y, st.heading}), b = compose(now, Pose2{st.x, st.y, st.heading});
      r.would_move_m = std::hypot(a.x - b.x, a.y - b.y);
      if (r.would_move_m > 1e-4 || std::fabs(geom::wrap(a.h - b.h)) > 1e-5) ++stats_.c_changes;
      stats_.would_move_sum_m += r.would_move_m;
      stats_.would_move_max_m = std::max(stats_.would_move_max_m, r.would_move_m);
      if (r.rep.anchored) {
        ++stats_.anchors_used;
        stats_.anchor_outweighed += static_cast<std::uint64_t>(r.rep.new_edges_rejected);
      }
    }
    if (trace_ != nullptr || run_f_ != nullptr) {
      write_trace(trace_, st, r, home_pose);
      write_trace(run_f_, st, r, home_pose);
    }
    prev_ = st;
    have_prev_ = true;
    r.redraw = (cfg_.redraw || cfg_.reanchor) && r.rep.solved &&!r.rep.moved.empty() && (r.rep.max_move_m >= cfg_.redraw_move_m || r.rep.max_turn_rad >= cfg_.redraw_turn_rad);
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

  // An epoch of the mapper's ledger ends (map_ledger.hpp): what was drawn since the last station is kept with the two stations at its ends, the last one
  // and `st` (the node add_station is about to make), at the poses the drawing had them: the graph's pose of the last, and `st` under the correction in
  // force. `shift`: the worker's own shift of the map frame (null or off: none). Call it before add_station. False when the mapper keeps no ledger.
  bool close_epoch(Mapper* m, const Station& st, const FrameOrigin* shift) {
    if (!m->ledger_on()) return false;
    EpochTag t;
    const int j = static_cast<int>(corr_.size());
    const Pose2 b = compose(corr_.correction(), Pose2{st.x, st.y, st.heading});
    t.node[1] = j;
    t.at[1][0] = b.x;
    t.at[1][1] = b.y;
    t.at[1][2] = b.h;
    if (j > 0) {
      const Pose2 a = corr_.map_pose_of(j - 1);
      t.node[0] = j - 1;
      t.at[0][0] = a.x;
      t.at[0][1] = a.y;
      t.at[0][2] = a.h;
    }
    if (shift != nullptr && shift->on) {
      t.shift[0] = shift->x;
      t.shift[1] = shift->y;
      t.shift[2] = shift->heading;
    }
    if (!m->ledger_close(t)) {
      ++stats_.reanchor_failures;
      return false;
    }
    return true;
  }

  // THE RE-ANCHOR: the mapper's ledger made into the map again with every epoch moved by what its two stations moved since it was drawn (Mapper::reanchor).
  // False, with the map as it was, when the mapper has no ledger, it is full or the moved map does not fit the tiles.
  bool reanchor(Mapper* live) {
    const bool ok = live->reanchor([this](const EpochTag& t, RigidMove* ta, RigidMove* tb) { return end_moves(t, ta, tb); });
    if (ok) {
      ++stats_.reanchors;
      const LedgerStats& ls = live->ledger()->stats();
      stats_.reanchor_epochs_moved += ls.epochs_moved;
      stats_.reanchor_cells += ls.cells_written;
      stats_.reanchor_max_move_m = std::max(stats_.reanchor_max_move_m, ls.max_cell_move_m);
    } else {
      ++stats_.reanchor_failures;
    }
    return ok;
  }

  // What an epoch's two ends moved since it was drawn: where the graph has their nodes now against where the drawing had them (MapLedger::end_move).
  bool end_moves(const EpochTag& t, RigidMove* ta, RigidMove* tb) const {
    const int n = static_cast<int>(corr_.size());
    for (int e = 0; e < 2; ++e) {
      if (t.node[e] < 0 || t.node[e] >= n) continue;
      const Pose2 now = corr_.map_pose_of(t.node[e]);
      const double p[3] = {now.x, now.y, now.h};
      *(e == 0 ? ta : tb) = MapLedger::end_move(t, e, p);
    }
    return true;
  }

  const LiveCorrectionConfig& config() const { return cfg_; }
  const Corrector& corrector() const { return corr_; }
  void set_matcher(Corrector::MatchFn m) { corr_.set_matcher(std::move(m)); }  // (host tests: a matcher that knows the truth)
  Pose2 correction() const { return corr_.correction(); }
  std::size_t size() const { return corr_.size(); }
  const Station& station(std::size_t i) const { return *stations_[i]; }

  struct Stats {
    std::uint64_t stations = 0, solves = 0, edges = 0, rejected = 0, agree_refused = 0, candidates = 0, matched = 0, pair_refused = 0, redraws = 0;
    // The fix gate (corrector.hpp FixGateConfig): accepted pairs that reached it, those that passed, the fixes posted to the filter, and the reasons
    // the others were refused (a static string each, counted: the trace and the run report say them).
    std::uint64_t fix_offered = 0, fix_passed = 0, fix_posted = 0;
    // The home marker's anchors and the shadow record: stations that changed C, how far C would move the stations (sum, max), anchors used and stale, and
    // the match edges that an anchor's solve rejected or outweighed.
    std::uint64_t c_changes = 0, anchors_used = 0, anchors_stale = 0, anchor_outweighed = 0;
    double would_move_sum_m = 0, would_move_max_m = 0;
    // The re-anchors (reanchor()): done, refused (no ledger, full, no room), the epochs they moved and the cells they rewrote (all of them), the largest move
    // of a station they carried the drawing by.
    std::uint64_t reanchors = 0, reanchor_failures = 0, reanchor_epochs_moved = 0, reanchor_cells = 0;
    double reanchor_max_move_m = 0;
    // The last restore's stations matched through their own camera (another physical head than this run's), and those of no known mount (left
    // out of matching).
    std::uint64_t own_camera_stations = 0, unknown_mount_stations = 0;
    static constexpr int kReasons = 12;
    const char* reason[kReasons] = {};
    std::uint64_t reason_n[kReasons] = {};
  };
  const Stats& stats() const { return stats_; }

  // The saved map's graph back (the keeper's start): every station with its features and sweep, the corrected poses as the odometry
  // frame (the filter of this run starts at the saved map's last pose, so the saved stations are where the map has them: the
  // correction starts at the identity), the legs' covariances and the match edges. False when a station object or a keyframe is
  // missing: the run then has no corrections for this map. `dir` is the map's directory.
  // A station taken with another camera mount than this run's (StationRow mount_id; an old map's, by its save time: recording_mount.hpp
  // saved_map_mount) is matched through its own (cfg_.corr_for_mount; rover-bot#164).
  bool restore(const LoadedMap& lm, const std::string& dir) {
    const RevisionInfo& info = lm.info;
    if (lm.stations.size() != info.stations.size()) return false;
    stats_.own_camera_stations = stats_.unknown_mount_stations = 0;  // (this restore's)
    const MountLines map_mount = cfg_.corr_for_mount ? saved_map_mount(info.mount, info.saved_wall_ns, cfg_.mount, nullptr) : MountLines();
    const std::vector<MountLines> mounts = station_mounts(info, map_mount, cfg_.corr_for_mount ? cfg_.mount : MountLines(), nullptr);
    std::map<std::uint32_t, CorrectorConfig> own;  // the settings for each mount id of another head than this run's
    for (std::size_t k = 0; k < info.stations.size(); ++k) {
      const StationRow& row = info.stations[k];
      const Station& st = *lm.stations[k];
      const CorrectorConfig* cc = &cfg_.corr;
      // A station whose mount the manifest cannot tell (map_dir.hpp kMountUnknown) is a node of the graph with no keyframes: never matched.
      const bool unknown = row.mount_id == kMountUnknown;
      if (unknown) ++stats_.unknown_mount_stations;
      // Of this run's physical head (map_dir.hpp same_physical_head): the settings, calibration and all, as before. Of another: its own lines.
      if (cfg_.corr_for_mount && !unknown && !mounts[k].empty() && !same_physical_head(mounts[k], cfg_.mount)) {
        auto it = own.find(row.mount_id);
        if (it == own.end()) it = own.emplace(row.mount_id, cfg_.corr_for_mount(mounts[k])).first;
        cc = &it->second;
        ++stats_.own_camera_stations;
      }
      StationRec rec;
      if (cc != &cfg_.corr) {
        rec.own_camera = true;
        rec.camera.mounted = cc->match.mounted;
        rec.camera.mount = cc->match.mount;
        rec.camera.tilt_rad = cc->match.cam.tilt_rad;
        rec.camera.roll_rad = cc->match.cam.roll_rad;
      }
      rec.id = row.id;
      rec.x = row.x;
      rec.y = row.y;
      rec.heading = row.heading;
      for (int c = 0; c < 9; ++c) rec.cov[c] = st.cov[c];
      for (const std::uint32_t kid : row.keyframe_ids) {
        if (unknown) break;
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
      rec.sweep.build(st, cfg_.corr.match.sweep);  // (the pan axis's offset is 80 mm on both mounts: only the camera differs)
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
  void write_trace(std::FILE* out, const Station& st, const Result& r, const Pose2* home_pose) {
    if (out == nullptr) return;
    const Pose2 mp = corr_.map_pose_of(r.node), c = corr_.correction();
    std::fprintf(out, "S,%u,,%lld,,%.5f,%.5f,%.5f,%.6g,%.6g,%.6g,%.5f,%.5f,%.5f,,,,,,,,,,,,,,,,,,,,,,,", st.id, static_cast<long long>(st.t_end_ns), st.x, st.y,
                 st.heading, st.cov[0], st.cov[4], st.cov[8], mp.x, mp.y, mp.h);
    std::fprintf(out, "%lld,%.5f,%.5f,%.5f,%.4f,%d,%.3f,%d,", static_cast<long long>(st.t_stop_ns), c.x, c.y, c.h, r.would_move_m, r.rep.anchored ? 1 : 0, r.rep.anchor_chi,
                 r.rep.new_edges_rejected);
    if (home_pose != nullptr) std::fprintf(out, "%.5f,%.5f,%.5f\n", home_pose->x, home_pose->y, home_pose->h);
    else std::fputs(",,\n", out);
    for (const PairLog& p : r.rep.pairs) {
      const Station& o = *stations_[static_cast<std::size_t>(p.i)];
      std::fprintf(out, "P,%u,%u,%lld,%lld,,,,,,,%.4f,%.4f,%.5f,%d,\"%s\",%.5f,%.5f,%.5f,%.5f,%d,%d,%d,%d,%d,%d,%d,%d,%.1f,%.3f,%d,%d,%d,\"%s\",%.5f,%.4f,,,,,,,,,,,\n", st.id,
                   o.id, static_cast<long long>(st.t_end_ns), static_cast<long long>(o.t_end_ns), p.rel_x, p.rel_y, p.rel_h, p.ok ? 1 : 0, p.why, p.delta, p.sd_delta, p.alpha,
                   p.sd_alpha, p.translation ? 1 : 0, p.heading_only ? 1 : 0, p.rotation_only ? 1 : 0, p.inliers, p.matches, p.cells, p.second_inliers, p.kf_pairs, p.az_span_deg,
                   p.rot_fraction, p.sweep_conclusive ? 1 : 0, p.sweep_veto ? 1 : 0, p.fix, p.fix_why, p.gate_head_dev, p.gate_nis);
    }
    std::fflush(out);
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
  Stats stats_, run_start_;
  std::FILE* trace_ = nullptr;   // --corrections-trace: one file for the process
  std::FILE* run_f_ = nullptr;   // corrections.csv of the run being recorded
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_LIVE_CORRECTION_HPP
