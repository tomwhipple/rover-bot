// pi/slam/station_keeper.hpp: what roverslam does at a station, on the map thread (rs-map): picks the keyframes, finds their
// corner features, writes them and the map to disk, and queues the announcements for the bus thread. Never on rs-core
// and never per frame: a station is a stop of several seconds, and the work (a few full-size decodes, ORB on each,
// a few fsyncs) takes well under one second on the Pi's core; while it runs the mapper's events wait in
// their ring (2048 deep, 55 s) and the camera's frames in the frame ring (they are dropped when it is full: nothing waits).
//
//   rs-frame   copies each frame's JPEG into the frame ring (slam_app.hpp) with its time and sharpness
//   rs-map     drain_frames() moves them to a history of the last kHistory frames; the MapWorker's detector says a station is
//              complete; on_station() chooses, describes, saves, announces
//   rs-bus     StationPublisher takes the announcements (station_publisher.hpp)
//
// SAVING (map_dir.hpp has the order): at each station, after its objects are on disk, a new revision of the map is committed:
// the tiles as the mapper has them, the station list, the keyframes. At a clean shutdown a last one is committed (flagged
// clean) when the map has changed since the last. A power cut loses the work since the last station.
#ifndef ROVER_SLAM_STATION_KEEPER_HPP
#define ROVER_SLAM_STATION_KEEPER_HPP

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "attitude.hpp"
#include "boot_clock.hpp"
#include "frame_origin.hpp"
#include "frame_source.hpp"
#include "keyframe.hpp"
#include "fix_slot.hpp"
#include "live_correction.hpp"
#include "map_dir.hpp"
#include "map_service.hpp"
#include "rest_check.hpp"
#include "spsc_ring.hpp"
#include "station_publisher.hpp"

namespace rover {
namespace slam {

constexpr std::size_t kHistory = 224;  // frames kept: 15 s at the camera's 15 a second
constexpr std::size_t kMaxFullGrey = static_cast<std::size_t>(1280) * 960;
constexpr std::int64_t kViewFrameWindowNs = 80000000;   // a view keyframe's frame is the one in the history within this of the pose's (it is the same frame's time)
constexpr std::int64_t kViewCommitNs = 10000000000LL;   // view keyframes commit the map at most this often (the pause commits the rest)

struct KeeperConfig {
  std::string root;                  // the maps' directory; empty: nothing is saved and no keyframe is kept
  std::string map_id;
  std::int64_t pan_lag_ns = 0;
  KeyframeRule rule;
  float cell_m = 0.05f;
  std::string boot_id;
  double pan_sign = 1.0;  // a rising State pan turns the head to the left when +1 (the rest record's pan is positive to the left)
};

// The start-up check of where the rover is (rest_check.hpp), armed by main when a saved map is continued and has a rest record.
struct RestArm {
  bool armed = false;
  RestCheckParams params;
  RestRecord rec;                       // what was saved
  std::vector<unsigned char> jpeg;      // the saved frame
  bool new_on_differ = false;           // a start that went on with the newest map only if verified: the map is dropped for a new one when the views differ
  std::string how;                      // "start", "load" or "continue": for the log
};

// What the check came to, for rs-map's loop to act on (once).
struct RestOutcome {
  enum Kind { kNone, kAgree, kDiffer, kNoView } kind = kNone;
  std::string text;  // the numbers and the rule applied, in words
  bool new_on_differ = false;
  std::string how;
};

struct KeeperStats {
  std::uint64_t stations = 0, keyframes = 0, keyframes_no_frame = 0, decode_failures = 0, describe_failures = 0;
  std::uint64_t saves = 0, save_failures = 0, frames_seen = 0, frames_too_big = 0;
  std::int64_t decode_ns_sum = 0, decode_ns_max = 0;
  std::int64_t describe_ns_sum = 0, describe_ns_max = 0;   // ORB on one full-size frame
  std::int64_t station_ns_sum = 0, station_ns_max = 0;     // a station's whole work
  std::int64_t save_ns_sum = 0, save_ns_max = 0;           // a revision's commit
  std::uint64_t features_sum = 0, jpeg_bytes_sum = 0, save_bytes_last = 0;
  std::int64_t last_save_ns = 0;
  std::uint64_t corrections = 0, matches = 0, redraw_failures = 0, announce_dropped = 0;  // the corrector's (live_correction.hpp)
  std::uint64_t views = 0, views_no_frame = 0, views_off = 0, view_commits = 0;  // view keyframes (view_keyframe.hpp): kept, no frame in the history, keyframes off
};

class Keeper : public StationHandler {
 public:
  Keeper(const KeeperConfig& cfg, GreyDecoder* decoder, KeyframeDescriber* describer, SpscRing<KeyFrameSlot>* frames, SpscRing<KeepMsg>* out)
      : cfg_(cfg), decoder_(decoder), describer_(describer), frames_(frames), out_(out), hist_(new KeyFrameSlot[kHistory]), grey_(kMaxFullGrey), md_(cfg.root, cfg.map_id) {}

  // The breakaway floors to write into the next revisions (the explorer's, kept up to date by the map thread; or the ones a run started with).
  void set_floors(const float f[4]) {
    have_floors_ = true;
    for (int k = 0; k < 4; ++k) floors_[k] = f[k];
  }

  // The map this run goes on with (null: a new map). Opens the directory when saving.
  bool start(const LoadedMap* loaded, std::string* err) {
    if (loaded != nullptr) {
      info_ = loaded->info;
      for (const StationRow& s : info_.stations) next_station_ = std::max<std::uint32_t>(next_station_, s.id + 1);
      for (const KeyframeRow& k : info_.keyframes) next_kf_ = std::max<std::uint32_t>(next_kf_, k.id + 1);
      saved_revision_ = info_.map_revision;
    }
    info_.map_id = cfg_.map_id;
    info_.cell_m = cfg_.cell_m;
    info_.boot_id = cfg_.boot_id;
    if (cfg_.root.empty()) return true;
    if (!md_.open(&next_seq_)) {
      *err = md_.error();
      return false;
    }
    open_ = true;
    if (std::FILE* nf = std::fopen((md_.path() + "/name").c_str(), "r")) {  // the name a console gave this map (on_save), if it did
      char b[512] = {};
      const std::size_t got = std::fread(b, 1, sizeof b - 1, nf);
      std::fclose(nf);
      name_.assign(b, got);
    }
    if (live_ && loaded != nullptr && !loaded->info.stations.empty() && !live_->restore(*loaded, md_.path())) {
      live_.reset();
      std::fputs("roverslam: warning: the saved map's stations cannot be read back for matching: this run makes no corrections\n", stderr);
    }
    return true;
  }

  // The IMU thread's accelerometer samples for the keyframes' attitude (not owned; null: no attitude is kept).
  void set_imu_ring(SpscRing<ImuMsg>* ring) { imu_ = ring; }

  // The accelerometer samples into the attitude track (rs-map, every pass and before a station is made).
  void drain_imu() {
    if (imu_ == nullptr) return;
    while (ImuMsg* m = imu_->front()) {
      if (m->kind == 0 && m->report_id == 0x01) att_.add_accel(m->t_ns, static_cast<double>(m->v[0]), static_cast<double>(m->v[1]), static_cast<double>(m->v[2]));
      imu_->pop();
    }
  }

  std::uint32_t next_station_id() const { return next_station_; }
  bool saving() const { return open_; }
  const KeeperStats& stats() const { return stats_; }
  const std::string& keyframe_dir_root() const { return md_.path(); }
  const std::vector<StationRow>& station_rows() const { return info_.stations; }

  // ---- where the rover is (rest_check.hpp) ----
  void arm_rest_check(const RestArm& a) {
    rest_ = a;
    rest_done_ = !a.armed;
    rest_t0_ = 0;
    rest_attempts_ = rest_differ_ = 0;
  }
  void set_roverd(const RoverdWitness* w) { roverd_ = w; }
  // After the outcome was handed over, or never: false. Once true, the check is over.
  bool take_rest_outcome(RestOutcome* o) {
    if (!outcome_pending_) return false;
    outcome_pending_ = false;
    *o = outcome_;
    return true;
  }
  // The run is being thrown away (the views disagreed, a new map follows): nothing more is saved, so the map on disk stays as it was saved.
  void abandon_final_save() { abandoned_ = true; }

  // StationHandler: rs-map's loop, every pass. Compares the first frame at rest with the saved one.
  void on_idle(const Mapper& m, const PoseIn& last_pose, bool have_last, std::int64_t now) override {
    if (rest_done_ || !rest_.armed) return;
    if (rest_t0_ == 0) rest_t0_ = now;
    drain_frames();
    if (now - rest_t0_ > kRestDeadlineNs)
      return finish_rest(RestOutcome::kNoView, "no frame at rest near the saved pan within 30 s of the start (last obstacle: " + rest_block_ + ")");
    if (now - rest_try_ns_ < kRestEveryNs) return;
    if (decoder_ == nullptr || describer_ == nullptr) return finish_rest(RestOutcome::kNoView, "this build has no JPEG decoder or ORB to compare frames");
    if (!have_last || last_pose.driven || std::fabs(last_pose.v) > 0.02 || std::fabs(last_pose.w) > 0.05) {  // not at rest
      rest_block_ = have_last ? "the filter says the rover is moving" : "no pose yet";
      return;
    }
    if (count_ == 0) {
      rest_block_ = "no camera frame has come";
      return;
    }
    const KeyFrameSlot& f = hist_[(head_ + count_ - 1) % kHistory];
    if (f.sensor_boot_ns == rest_frame_ns_) return;  // tried this frame
    double pan = 0;
    if (!steady_pan(m, f.sensor_boot_ns, &pan)) {
      rest_block_ = "the head's pan is not steady, or State's pan is not held";
      return;
    }
    const double pan_left = cfg_.pan_sign * pan;
    if (std::fabs(pan_left - rest_.rec.pan_left_deg) > rest_.params.max_pan_diff_deg) {  // the head is elsewhere: wait for it
      char b[96];
      std::snprintf(b, sizeof b, "the head is at %+.1f deg, the saved view at %+.1f", pan_left, rest_.rec.pan_left_deg);
      rest_block_ = b;
      return;
    }
    rest_try_ns_ = now;
    rest_frame_ns_ = f.sensor_boot_ns;
    const std::int64_t t0 = boot_ns();
    if (!rest_saved_ok_) {  // the saved frame's features, once
      int w = 0, h = 0;
      if (!decoder_->decode_full_grey(rest_.jpeg.data(), rest_.jpeg.size(), grey_.data(), grey_.size(), &w, &h) || !describer_->describe(grey_.data(), w, h, &rest_saved_)) {
        return finish_rest(RestOutcome::kNoView, "the saved rest frame cannot be read");
      }
      rest_saved_ok_ = true;
    }
    int w = 0, h = 0;
    FeatureSet now_f;
    if (!decoder_->decode_full_grey(f.data, f.size, grey_.data(), grey_.size(), &w, &h) || !describer_->describe(grey_.data(), w, h, &now_f)) return;
    std::string why;
    const Continuity c = roverd_ != nullptr ? judge_continuity(rest_.rec, cfg_.boot_id, *roverd_, &why) : Continuity::kNone;
    if (roverd_ == nullptr) why = "no State seen";
    const RestVerdict v = judge_rest(rest_saved_, rest_.rec.pan_left_deg, now_f, pan_left, c == Continuity::kContinuous, rest_.params);
    ++rest_attempts_;
    const double ms = static_cast<double>(boot_ns() - t0) / 1e6;
    std::string text = v.why + (c == Continuity::kContinuous ? "; roverd ran on since the save and relayed no command" : "; roverd's evidence is missing (" + why + ")");
    char b[64];
    std::snprintf(b, sizeof b, "; the check took %.0f ms", ms);
    text += b;
    if (v.agree) return finish_rest(RestOutcome::kAgree, text);
    if (++rest_differ_ >= kRestDifferAttempts) return finish_rest(RestOutcome::kDiffer, text);
  }

  // The frame ring's frames into the history (rs-map, every pass).
  void drain_frames() {
    while (KeyFrameSlot* s = frames_->front()) {
      ++stats_.frames_seen;
      std::size_t pos;
      if (count_ < kHistory) {
        pos = (head_ + count_) % kHistory;
        ++count_;
      } else {  // full: the oldest is overwritten
        pos = head_;
        head_ = (head_ + 1) % kHistory;
      }
      copy_slot(&hist_[pos], *s);
      frames_->pop();
    }
  }

  // StationHandler: a station is complete (rs-map).
  void on_station(const Station& st_in, Mapper& mapper, const PoseIn& last_pose, bool have_last) override {
    const std::int64_t t0 = boot_ns();
    drain_frames();
    drain_imu();
    Station st = st_in;
    st.n_keyframes = 0;
    ++stats_.stations;
    const std::int64_t wall = wall_ns(), boot = boot_ns();
    StationRow row;
    row.id = st.id;
    row.x = st.x;
    row.y = st.y;
    row.heading = st.heading;
    for (int k = 0; k < 9; ++k) row.cov[k] = st.cov[k];
    row.t_stop_boot_ns = st.t_stop_ns;
    row.stamp_wall_ns = wall - (boot - st.t_stop_ns);
    std::vector<KeyframeRow> kfs;
    std::vector<KeyframeFeat> feats;
    if (open_ && decoder_ != nullptr && describer_ != nullptr) {
      FrameInfo infos[kHistory];
      std::size_t idx[kHistory];
      std::size_t n = 0;
      for (std::size_t i = 0; i < count_; ++i) {
        const KeyFrameSlot& f = hist_[(head_ + i) % kHistory];
        if (f.sensor_boot_ns < st.t_stop_ns - 1000000000LL || f.sensor_boot_ns > st.t_end_ns + 1000000000LL) continue;
        infos[n].t_ns = f.sensor_boot_ns;
        infos[n].sharpness = f.sharpness;
        idx[n++] = i;
      }
      KeyframePick picks[kMaxStationKeyframes];
      const std::size_t np = choose_keyframes(st, infos, n, cfg_.rule, picks);
      if (np == 0) ++stats_.keyframes_no_frame;
      for (std::size_t p = 0; p < np; ++p) {
        const KeyFrameSlot& f = hist_[(head_ + idx[picks[p].frame]) % kHistory];
        int w = 0, h = 0;
        const std::int64_t d0 = boot_ns();
        if (!decoder_->decode_full_grey(f.data, f.size, grey_.data(), grey_.size(), &w, &h)) {
          ++stats_.decode_failures;
          continue;
        }
        const std::int64_t d1 = boot_ns();
        FeatureSet fs;
        if (!describer_->describe(grey_.data(), w, h, &fs)) {
          ++stats_.describe_failures;
          continue;
        }
        const std::int64_t d2 = boot_ns();
        stats_.decode_ns_sum += d1 - d0;
        stats_.decode_ns_max = std::max(stats_.decode_ns_max, d1 - d0);
        stats_.describe_ns_sum += d2 - d1;
        stats_.describe_ns_max = std::max(stats_.describe_ns_max, d2 - d1);
        KeyframeRow k;
        k.id = next_kf_++;
        k.station_id = st.id;
        k.pan_deg = picks[p].pan_deg;
        k.x = st.x;
        k.y = st.y;
        k.heading = st.heading;
        k.capture_wall_ns = wall - (boot - f.sensor_boot_ns);
        if (imu_ != nullptr) {
          const Attitude at = att_.at(f.sensor_boot_ns);
          k.att_valid = at.valid;
          k.att_pitch_rad = at.pitch_down_rad;
          k.att_roll_rad = at.roll_right_rad;
        }
        if (!md_.write_keyframe(&k, f.sensor_boot_ns, f.data, f.size, fs)) {
          ++stats_.save_failures;
          last_error_ = md_.error();
          continue;
        }
        stats_.features_sum += fs.points.size();
        stats_.jpeg_bytes_sum += f.size;
        ++stats_.keyframes;
        st.keyframe_ids[st.n_keyframes++] = k.id;
        row.keyframe_ids.push_back(k.id);
        kfs.push_back(k);
        if (live_) {
          KeyframeFeat kf;
          kf.pan_rad = picks[p].pan_deg * 3.14159265358979323846 / 180.0;
          kf.att_valid = k.att_valid;
          kf.att_pitch_rad = k.att_pitch_rad;
          kf.att_roll_rad = k.att_roll_rad;
          kf.width = fs.width;
          kf.height = fs.height;
          kf.pts = fs.points;
          kf.desc = fs.descriptors;
          feats.push_back(std::move(kf));
        }
      }
    }
    // The corrector (live_correction.hpp): this station is a node of the graph, matched against the ones before it. The station's
    // own pose (st) stays the odometry frame's, as the object on disk has it; the row, the announcement and the saved revision
    // carry the map frame's.
    LiveCorrector::Result cr;
    bool corrected = false;
    const bool applies = live_ && live_->applying();  // false: SHADOW: the corrector's record says what it would do, and nothing here changes
    if (live_) {
      // The home marker's sighting held for this stop (on_home_anchor): an anchor of the graph, unless it has gone stale. Where the corrector is
      // shadow, the home fix has moved the frame itself, and this copy only lets the shadow graph say what it would have done with the same evidence.
      HomeAnchor anchor;
      const HomeAnchor* ap = nullptr;
      if (have_anchor_) {
        have_anchor_ = false;
        if (st.t_stop_ns - pending_anchor_.t_ns > kAnchorMaxAgeNs) live_->note_anchor_stale();
        else {
          anchor = pending_anchor_;
          if (!live_->applying()) {  // the worker shifted the frame itself: the anchor is that whole shift of the odometry frame
            if (frame_shift_ != nullptr && frame_shift_->on) {
              anchor.turn = frame_shift_->heading;
              anchor.tx = frame_shift_->x;
              anchor.ty = frame_shift_->y;
              anchor.on_odom = true;
              ap = &anchor;
            }
          } else {
            ap = &anchor;
          }
        }
      }
      Pose2 hp{st.x, st.y, st.heading};
      if (frame_shift_ != nullptr && frame_shift_->on) frame_shift_->apply(&hp.x, &hp.y, &hp.h, nullptr);
      cr = live_->add_station(st, std::move(feats), ap, &hp);
    }
    if (applies) {
      const Pose2 mp = live_->corrector().map_pose_of(cr.node);
      row.x = mp.x;
      row.y = mp.y;
      row.heading = mp.h;
      row.has_odom = true;
      row.odom_x = st.x;
      row.odom_y = st.y;
      row.odom_h = st.heading;
      if (cr.node > 0)
        for (int c = 0; c < 9; ++c) row.leg_cov[c] = live_->corrector().leg_cov_of(cr.node)[c];
      corrected = cr.rep.correction_changed;
      if (cr.rep.have_fix && fix_slot_ != nullptr) fix_slot_->post(cr.rep.fix);  // the filter's covariance: before the next frame it steps
      if (cr.node > 0)
        std::fprintf(stderr, "roverslam: station %u: %d candidates, %d matched, %d refused by the pair match, %d refused as repeated structure, %d edges, %d rejected by the graph; max move %.3f m %.1f deg%s%s%s%s\n", st.id,
                     cr.rep.candidates, cr.rep.matched, cr.rep.refused, cr.rep.agree_refused, cr.rep.edges_added, cr.rep.edges_rejected, cr.rep.max_move_m,
                     cr.rep.max_turn_rad * 180.0 / 3.14159265358979323846, cr.redraw ? ", redraw" : "", corrected ? ", C changed" : "",
                     cr.rep.why[0] != '\0' ? ", first refusal: " : "", cr.rep.why);
      // The pose fixes, one line for each pair the matcher accepted (what a person reads in the log and the run report: "pose fix: ...").
      for (const PairLog& p : cr.rep.pairs) {
        if (!p.ok || !live_->config().corr.fix.enabled) continue;
        if (p.fix != 0 && cr.rep.have_fix && &p == &cr.rep.pairs[static_cast<std::size_t>(cr.rep.fix_pair)])
          std::fprintf(stderr, "roverslam: pose fix: station %u is where station %u was (heading %.1f deg off the gyro's, place %.1f sd, %d inliers): the covariance falls, the map frame moves\n", st.id,
                       live_->station(static_cast<std::size_t>(p.i)).id, p.gate_head_dev * 180.0 / 3.14159265358979323846, std::sqrt(p.gate_nis), p.inliers);
        else if (p.fix == 2)
          std::fprintf(stderr, "roverslam: pose fix (watching only): station %u against station %u would pass the gate\n", st.id, live_->station(static_cast<std::size_t>(p.i)).id);
        else if (p.fix == 0)
          std::fprintf(stderr, "roverslam: pose fix refused: station %u against station %u: %s\n", st.id, live_->station(static_cast<std::size_t>(p.i)).id,
                       p.fix_why[0] != '\0' ? p.fix_why : "other");
      }
    } else if (live_ && cr.node > 0) {
      std::fprintf(stderr, "roverslam: corrections (shadow) station %u: %d candidates, %d accepted, %d refused%s; the correction would move this station %.3f m (nothing applied)\n", st.id,
                   cr.rep.candidates, cr.rep.matched, cr.rep.refused, cr.rep.anchored ? ", with the home sighting as an anchor" : "", cr.would_move_m);
    }
    // The home marker's shifts of the map frame (map_service.hpp MapObserver): a station made after a fix is where the grid, drawn in the shifted
    // frame, has it. (The stations before a fix keep the pose they were saved at, like the cells drawn then.)
    if (frame_shift_ != nullptr && frame_shift_->on) frame_shift_->apply(&row.x, &row.y, &row.heading, row.cov);
    bool durable = true;
    if (open_) {
      durable = md_.write_station(st, row.stamp_wall_ns);
      if (!durable) {
        ++stats_.save_failures;
        last_error_ = md_.error();
      }
    }
    if (live_ && !durable) live_.reset();  // the station is not kept: the graph would have a node the map does not
    if (durable) {
      info_.stations.push_back(row);
      for (const KeyframeRow& k : kfs) info_.keyframes.push_back(k);
      next_station_ = std::max(next_station_, st.id + 1);
      if (applies) {
        bool redrawn = false;
        if (cr.redraw) {
          redrawn = live_->redraw(&mapper);
          if (!redrawn) {
            ++stats_.redraw_failures;
            last_error_ = "the redrawn map did not fit the tiles";
          }
        }
        for (const int k : cr.rep.moved) {  // the rows and the map frame's poses of the stations the solve moved
          if (static_cast<std::size_t>(k) >= info_.stations.size()) continue;
          const Pose2 mp = live_->corrector().map_pose_of(k);
          info_.stations[static_cast<std::size_t>(k)].x = mp.x;
          info_.stations[static_cast<std::size_t>(k)].y = mp.y;
          info_.stations[static_cast<std::size_t>(k)].heading = mp.h;
        }
        if (corrected || redrawn) {
          const Pose2 c = live_->correction();
          pend_c_[0] = c.x;
          pend_c_[1] = c.y;
          pend_c_[2] = c.h;
          pend_redrawn_ = redrawn;
          pend_ = true;
          ++stats_.corrections;
        }
        stats_.matches += static_cast<std::uint64_t>(cr.rep.edges_added);
      }
      if (open_) commit(mapper, last_pose, have_last, false);
      queue_announcements(st, row, kfs, mapper.grid().revision());
      if (applies && (corrected || !cr.rep.moved.empty())) queue_correction(cr.rep, mapper.grid().revision());
    }
    const std::int64_t dt = boot_ns() - t0;
    stats_.station_ns_sum += dt;
    stats_.station_ns_max = std::max(stats_.station_ns_max, dt);
  }

  // StationHandler: a view keyframe (view_keyframe.hpp, rs-map): the camera's frame at v.t_ns, as the camera sent it, kept and announced exactly as a
  // station's keyframe is (the same files, the same message), with the station id kViewStation: it is no station and is not in the pose graph (its
  // pose is a moving body's, with no sweep behind it to match against). No corner features are found for it (the file has none: n_features 0),
  // so it costs a file write and no decode. The map is committed at most every kViewCommitS, and at the pause (on_view_idle).
  void on_view(const ViewRequest& v, Mapper& mapper, const PoseIn& last_pose, bool have_last) override {
    drain_frames();
    drain_imu();
    if (!open_ || decoder_ == nullptr || describer_ == nullptr) {  // keyframes are off in this run (no maps' directory, HTTP or OpenCV)
      ++stats_.views_off;
      return;
    }
    const KeyFrameSlot* best = nullptr;
    std::int64_t best_d = kViewFrameWindowNs + 1;
    for (std::size_t i = 0; i < count_; ++i) {
      const KeyFrameSlot& f = hist_[(head_ + i) % kHistory];
      const std::int64_t d = f.sensor_boot_ns > v.t_ns ? f.sensor_boot_ns - v.t_ns : v.t_ns - f.sensor_boot_ns;
      if (d < best_d) {
        best_d = d;
        best = &f;
      }
    }
    if (best == nullptr) {
      ++stats_.views_no_frame;
      return;
    }
    const std::int64_t wall = wall_ns(), boot = boot_ns();
    KeyframeRow k;
    k.id = next_kf_;
    k.station_id = kViewStation;
    k.pan_deg = v.pan_deg;
    k.x = v.x;
    k.y = v.y;
    k.heading = v.heading;
    k.capture_wall_ns = wall - (boot - best->sensor_boot_ns);
    if (imu_ != nullptr) {
      const Attitude at = att_.at(best->sensor_boot_ns);
      k.att_valid = at.valid;
      k.att_pitch_rad = at.pitch_down_rad;
      k.att_roll_rad = at.roll_right_rad;
    }
    const FeatureSet none;
    if (!md_.write_keyframe(&k, best->sensor_boot_ns, best->data, best->size, none)) {
      ++stats_.save_failures;
      last_error_ = md_.error();
      return;
    }
    ++next_kf_;
    ++stats_.views;
    stats_.jpeg_bytes_sum += best->size;
    info_.keyframes.push_back(k);
    views_dirty_ = true;
    KeepMsg* m = out_->claim();
    if (m != nullptr) {
      m->kind = KeepMsg::kKeyframe;
      m->map_revision = mapper.grid().revision();
      m->kf_id = k.id;
      m->kf_station = k.station_id;
      m->x = static_cast<float>(k.x);
      m->y = static_cast<float>(k.y);
      m->yaw = static_cast<float>(k.heading);
      m->pan_rad = static_cast<float>(k.pan_deg * 3.14159265358979323846 / 180.0);
      m->capture_wall_ns = static_cast<std::uint64_t>(k.capture_wall_ns);
      out_->publish();
    } else {
      ++stats_.announce_dropped;
    }
    if (boot - last_view_commit_ns_ >= kViewCommitNs) commit_views(mapper, last_pose, have_last);
  }

  void on_view_idle(const Mapper& mapper, const PoseIn& last_pose, bool have_last) override {
    if (open_ && views_dirty_) commit_views(mapper, last_pose, have_last);
  }

  // StationHandler: the run is ending cleanly (rs-map, after the last event).
  void on_finish(const Mapper& mapper, const PoseIn& last_pose, bool have_last) override {
    if (!open_ || abandoned_) return;
    drain_frames();
    if (saved_once_ && !views_dirty_ && mapper.grid().revision() == saved_revision_ && mapper.map_revision() == saved_map_revision_ && info_.clean) {
      write_rest(mapper, last_pose, have_last, "shutdown");  // (the newest revision is clean already: only the frame is new)
      return;
    }
    if (!saved_once_ && mapper.grid().tiles() == 0 && info_.stations.empty()) return;  // nothing to keep
    const std::uint64_t fails = stats_.save_failures;
    commit(mapper, last_pose, have_last, true);
    if (stats_.save_failures == fails) write_rest(mapper, last_pose, have_last, "shutdown");
  }

  // Whether the pose of this run is the one the map says (a new map, or a continued one that was checked, vouched for or measured): only then
  // is a rest record written, so that a guess is never made into the next start's evidence. Set by the app; the default says yes.
  void set_pose_trusted(std::function<bool()> f) { trusted_ = std::move(f); }

  // StationHandler: a save on request (the console's): a revision now, as the mapper stands, not flagged clean; the name goes in a
  // file of its own beside the revisions (<map>/name), so that no revision's format changes.
  bool on_save(const Mapper& mapper, const PoseIn& last_pose, bool have_last, const char* name, std::string* why) override {
    if (!open_) {
      *why = "this run keeps no saved map (no maps directory)";
      return false;
    }
    drain_frames();
    const std::uint64_t fails = stats_.save_failures;
    commit(mapper, last_pose, have_last, false);
    if (stats_.save_failures != fails) {
      *why = "the save failed: " + last_error_;
      return false;
    }
    write_rest(mapper, last_pose, have_last, "save");  // (when the rover stands: a later load of this name can then be checked)
    std::string err;
    const std::size_t n = std::strlen(name);
    if (!map_dir_detail::atomic_write(md_.path() + "/name", name, n, &err)) {
      *why = "the map was saved, but its name was not: " + err;
      return false;
    }
    name_.assign(name, n);
    return true;
  }
  // The name a save gave the map ("" until then), and the newest revision on disk (0: none).
  const char* map_name() const { return name_.c_str(); }
  // The map's revision as the bus has it (MapTiles.revision: one counter over the occupancy grid and both layers) at the newest save. A
  // map continued and not yet saved again: the occupancy grid's revision it was saved with (the manifest keeps no other).
  std::uint64_t saved_revision() const { return saved_once_ ? saved_map_revision_ : saved_revision_; }

  const std::string& last_error() const { return last_error_; }

  // The corrector (live_correction.hpp), or null. Set before start(); start() puts the saved map's graph into it (and drops it when it
  // cannot: this run then has no corrections).
  void set_live(std::unique_ptr<LiveCorrector> l) { live_ = std::move(l); }
  // Where the corrector's pose fixes go for the filter (fix_slot.hpp; not owned; null: none are sent).
  void set_fix_slot(FixSlot* s) { fix_slot_ = s; }
  // The map frame's home-marker shift (MapWorker::frame_shift(); read on rs-map, where the worker changes it): put on the rows of the stations saved.
  void set_frame_shift(const FrameOrigin* s) { frame_shift_ = s; }
  // The map's home metadata (map_dir.hpp RevisionInfo::has_home): set on a NEW map; a saved map's own stays.
  void set_home_marker(bool home) {
    if (!info_.has_home) {
      info_.has_home = true;
      info_.home_marker = home;
    }
  }
  const LiveCorrector* live() const { return live_.get(); }
  LiveCorrector* live() { return live_.get(); }

  // StationHandler: the home marker's agreed sighting (map_service.hpp). Kept for the next station as an anchor of the graph, the newest replacing an older
  // one that has not met a station (the same evidence, a better fix). TRUE only where the graph is the one that moves the frame.
  bool on_home_anchor(const FrameOrigin& shift, const MapObserver::ShiftDetail& d, std::int64_t t_ns) override {
    if (!live_) return false;
    HomeAnchor a;
    a.turn = shift.heading;
    a.tx = shift.x;
    a.ty = shift.y;
    a.heading = d.heading;
    a.sd_m = d.sigma_m;
    a.sd_h = d.sigma_turn;
    a.t_ns = t_ns;
    pending_anchor_ = a;
    have_anchor_ = true;
    return live_->applying();
  }

  // StationHandler: the correction when it changed (read once by the map worker after on_station).
  bool take_correction(double* cx, double* cy, double* ch, bool* redrawn) override {
    if (!pend_) return false;
    *cx = pend_c_[0];
    *cy = pend_c_[1];
    *ch = pend_c_[2];
    *redrawn = pend_redrawn_;
    pend_ = false;
    return true;
  }

 private:
  static constexpr std::int64_t kRestDeadlineNs = 30000000000LL;  // no verdict by then: no view
  static constexpr std::int64_t kRestEveryNs = 400000000LL;       // a try at most this often
  static constexpr int kRestDifferAttempts = 3;                   // views that differ this many times (on different frames) are a verdict

  // State's pan at the exposure of a frame (the head's pan then, lag taken off), when it was steady over the 0.3 s before (the head does not
  // move between two frames that are compared).
  bool steady_pan(const Mapper& m, std::int64_t frame_ns, double* pan) const {
    double a = 0, b = 0;
    const std::int64_t t = frame_ns - cfg_.pan_lag_ns;
    if (!m.pan_at_time(t, &a) || !m.pan_at_time(t - 300000000LL, &b)) return false;
    if (std::fabs(a - b) > 0.5) return false;
    *pan = a;
    return true;
  }

  void finish_rest(RestOutcome::Kind k, const std::string& text) {
    rest_done_ = true;
    outcome_.kind = k;
    outcome_.text = text;
    outcome_.new_on_differ = rest_.new_on_differ;
    outcome_.how = rest_.how;
    outcome_pending_ = true;
  }

  // The rest record of the revision just saved: the newest steady frame, the head's pan, the pose and what roverd said. Only when the pose is
  // trusted and the rover stands. Best effort: a failure is a line in the log and the next start begins a new map.
  void write_rest(const Mapper& m, const PoseIn& last, bool have_last, const char* how) {
    const auto skip = [&](const char* why) {
      std::fprintf(stderr, "roverslam: no rest record with this save (%s): the next start will not be able to check the view\n", why);
    };
    if (!open_ || next_seq_ < 2) return;
    if (count_ == 0) return skip("no camera frame was kept");
    if (!have_last) return skip("no pose yet");
    if (trusted_ && !trusted_()) return skip("the pose of this run is not verified");
    if (last.driven || std::fabs(last.v) > 0.02 || std::fabs(last.w) > 0.05) return skip("the rover was moving");
    for (std::size_t k = 0; k < count_ && k < 30; ++k) {  // the newest frames first, a couple of seconds back at most
      const KeyFrameSlot& f = hist_[(head_ + count_ - 1 - k) % kHistory];
      double pan = 0;
      if (!steady_pan(m, f.sensor_boot_ns, &pan)) {
        if (k + 1 == count_ || k + 1 == 30) return skip("the head was not steady, or State's pan is no longer held");
        continue;
      }
      RestRecord r;
      r.valid = true;
      r.revision = next_seq_ - 1;
      r.pan_left_deg = cfg_.pan_sign * pan;
      r.x = last.x;
      r.y = last.y;
      r.heading = last.heading;
      r.var_x = last.var_x;
      r.var_y = last.var_y;
      r.var_h = last.var_h;
      r.saved_wall_ns = wall_ns();
      r.boot_id = cfg_.boot_id;
      if (roverd_ != nullptr && roverd_->have) {
        r.have_roverd = true;
        r.roverd_synced = roverd_->synced;
        r.roverd_seq = roverd_->seq;
        r.roverd_intent_seq = roverd_->intent_seq;
        r.roverd_source_ns = roverd_->source_ns;
        r.roverd_hz = roverd_->hz;
      }
      r.how = how;
      std::string err;
      const std::string t = r.to_text();
      if (!map_dir_detail::atomic_write(md_.path() + "/rest.jpg", f.data, f.size, &err) || !map_dir_detail::atomic_write(md_.path() + "/rest.txt", t.data(), t.size(), &err)) {
        std::fprintf(stderr, "roverslam: warning: the rest record was not written (%s): the next start begins a new map\n", err.c_str());
      } else {
        std::fprintf(stderr, "roverslam: rest record for revision %llu (%s): pan %+.1f deg, pose x %.2f y %.2f heading %.0f deg\n", static_cast<unsigned long long>(r.revision), how,
                     r.pan_left_deg, r.x, r.y, r.heading * 180.0 / 3.14159265358979323846);
      }
      return;
    }
  }

  static void copy_slot(KeyFrameSlot* d, const KeyFrameSlot& s) {
    d->sensor_boot_ns = s.sensor_boot_ns;
    d->arrival_ns = s.arrival_ns;
    d->index = s.index;
    d->sharpness = s.sharpness;
    d->size = s.size;
    std::memcpy(d->data, s.data, s.size);
  }

  void queue_announcements(const Station& st, const StationRow& row, const std::vector<KeyframeRow>& kfs, std::uint64_t revision) {
    for (const KeyframeRow& k : kfs) {
      KeepMsg* m = out_->claim();
      if (m == nullptr) continue;
      m->kind = KeepMsg::kKeyframe;
      m->map_revision = revision;
      m->kf_id = k.id;
      m->kf_station = k.station_id;
      m->x = static_cast<float>(k.x);
      m->y = static_cast<float>(k.y);
      m->yaw = static_cast<float>(k.heading);
      m->pan_rad = static_cast<float>(k.pan_deg * 3.14159265358979323846 / 180.0);
      m->capture_wall_ns = static_cast<std::uint64_t>(k.capture_wall_ns);
      out_->publish();
    }
    KeepMsg* m = out_->claim();
    if (m == nullptr) return;
    m->kind = KeepMsg::kStation;
    m->map_revision = revision;
    m->station = StationMsg();
    m->station.id = st.id;
    m->station.x = static_cast<float>(st.x);
    m->station.y = static_cast<float>(st.y);
    m->station.yaw = static_cast<float>(st.heading);
    m->station.stamp_ns = static_cast<std::uint64_t>(row.stamp_wall_ns);
    m->station.n_keyframes = st.n_keyframes;
    for (std::uint32_t k = 0; k < st.n_keyframes; ++k) m->station.keyframe_ids[k] = st.keyframe_ids[k];
    m->station.var_x = static_cast<float>(st.cov[0]);
    m->station.var_y = static_cast<float>(st.cov[4]);
    if (live_ && live_->corrector().size() >= 2 && live_->corrector().size() == info_.stations.size()) {
      // the measured leg from the station before (the poses above are corrected: an edge made from them would say what the graph decided)
      const int n = static_cast<int>(live_->corrector().size()) - 1;
      const Pose2 leg = between(live_->corrector().odom_pose_of(n - 1), live_->corrector().odom_pose_of(n));
      const double* lc = live_->corrector().leg_cov_of(n);
      m->station.has_odo = true;
      m->station.odo_x = static_cast<float>(leg.x);
      m->station.odo_y = static_cast<float>(leg.y);
      m->station.odo_yaw = static_cast<float>(leg.h);
      m->station.odo_sigma = static_cast<float>(std::sqrt(std::max(lc[0] + lc[4], 1e-4)));
    }
    out_->publish();
  }

  // After a correction: the stations that moved, the match edges as they stand, and the signal that the graph is to go out now.
  void queue_correction(const CorrectionReport& rep, std::uint64_t revision) {
    const Corrector& c = live_->corrector();
    std::size_t edges = 0;
    for (const graph::Edge& e : c.graph().edges())
      if (e.kind == graph::Edge::kMatch && !e.rejected) ++edges;
    const std::size_t need = rep.moved.size() + edges + 2;
    if (out_->capacity() - out_->size() < need) {  // not enough room: the bus thread's table keeps its older poses until the next correction
      ++stats_.announce_dropped;
      return;
    }
    for (const int k : rep.moved) {
      if (static_cast<std::size_t>(k) + 1 == c.size()) continue;  // the new station was announced with its corrected pose
      KeepMsg* m = out_->claim();
      const Pose2 mp = c.map_pose_of(k);
      m->kind = KeepMsg::kPose;
      m->kf_station = c.graph().nodes()[static_cast<std::size_t>(k)].id;
      m->x = static_cast<float>(mp.x);
      m->y = static_cast<float>(mp.y);
      m->yaw = static_cast<float>(mp.h);
      out_->publish();
    }
    KeepMsg* m = out_->claim();
    m->kind = KeepMsg::kMatchesBegin;
    out_->publish();
    for (const graph::Edge& e : c.graph().edges()) {
      if (e.kind != graph::Edge::kMatch || e.rejected) continue;
      const Pose2 rel = between(c.map_pose_of(e.i), c.map_pose_of(e.j));
      m = out_->claim();
      m->kind = KeepMsg::kMatch;
      m->edge.from = c.graph().nodes()[static_cast<std::size_t>(e.i)].id;
      m->edge.to = c.graph().nodes()[static_cast<std::size_t>(e.j)].id;
      m->edge.x = static_cast<float>(rel.x);
      m->edge.y = static_cast<float>(rel.y);
      m->edge.yaw = static_cast<float>(rel.h);
      m->edge.sigma = e.has_dir ? 0.3f : 1.0f;
      out_->publish();
    }
    m = out_->claim();
    m->kind = KeepMsg::kCommit;
    m->map_revision = revision;
    out_->publish();
  }

  void commit_views(const Mapper& mapper, const PoseIn& last_pose, bool have_last) {
    commit(mapper, last_pose, have_last, false);
    ++stats_.view_commits;
    views_dirty_ = false;
    last_view_commit_ns_ = boot_ns();
  }

  void commit(const Mapper& mapper, const PoseIn& last_pose, bool have_last, bool clean) {
    const std::int64_t t0 = boot_ns();
    std::vector<MapStore::TileRef> refs;
    refs.reserve(mapper.grid().tiles());
    mapper.grid().for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
      refs.push_back(MapStore::TileRef{tx, ty, mapper.grid().tile_revision(tx, ty), cells});
    });
    if (live_ && live_->applying()) {  // the graph: its match edges and the correction (the stations' rows carry the poses and the odometry's)
      const Pose2 c = live_->correction();
      info_.has_correction = true;
      info_.corr_x = c.x;
      info_.corr_y = c.y;
      info_.corr_h = c.h;
      info_.matches.clear();
      for (const graph::Edge& e : live_->corrector().graph().edges()) {
        if (e.kind != graph::Edge::kMatch) continue;
        MatchRow m;
        m.i = static_cast<std::uint32_t>(e.i);
        m.j = static_cast<std::uint32_t>(e.j);
        m.delta = e.delta;
        m.sd_delta = e.sd_delta;
        m.has_dir = e.has_dir;
        m.alpha = e.alpha;
        m.sd_alpha = e.sd_alpha;
        m.tag = e.tag;
        m.rejected = e.rejected;
        info_.matches.push_back(m);
      }
    }
    info_.seq = next_seq_;
    info_.map_revision = mapper.grid().revision();
    info_.saved_wall_ns = wall_ns();
    info_.clean = clean;
    info_.have_last_pose = have_last;
    if (have_last) {
      info_.last_x = last_pose.x;
      info_.last_y = last_pose.y;
      info_.last_heading = last_pose.heading;
    }
    // The surface and stuck layers, and the breakaway floors (docs/2026-12-07-surfaces-and-breakaway.md).
    std::vector<MapStore::TileRef> surf_refs, stuck_refs;
    for (int layer = 0; layer < 2; ++layer) {
      const TileGrid* g = layer == 0 ? mapper.surface_grid() : mapper.stuck_grid();
      if (g == nullptr || g->tiles() == 0) continue;
      std::vector<MapStore::TileRef>& v = layer == 0 ? surf_refs : stuck_refs;
      v.reserve(g->tiles());
      g->for_each_tile([&](int tx, int ty, const std::int8_t* cells) { v.push_back(MapStore::TileRef{tx, ty, g->tile_revision(tx, ty), cells}); });
    }
    if (have_floors_) {
      info_.has_floors = true;
      for (int k = 0; k < 4; ++k) info_.floors[k] = floors_[k];
    }
    // The off-limits rectangles in force (the mapper's list: its off_limits layer is drawn from it), kept with every revision.
    info_.has_off_limits = true;
    info_.off_limits_text = mapper.off_limits().to_text();
    if (md_.commit(&info_, refs.data(), refs.size(), &surf_refs, &stuck_refs, mapper.surface_grid() != nullptr ? mapper.surface_grid()->revision() : 0,
                   mapper.stuck_grid() != nullptr ? mapper.stuck_grid()->revision() : 0)) {
      ++next_seq_;
      ++stats_.saves;
      saved_once_ = true;
      saved_revision_ = info_.map_revision;
      saved_map_revision_ = mapper.map_revision();
      stats_.save_bytes_last = revision_bytes();
    } else {
      ++stats_.save_failures;
      last_error_ = md_.error();
      info_.clean = false;
    }
    const std::int64_t dt = boot_ns() - t0;
    stats_.last_save_ns = dt;
    stats_.save_ns_sum += dt;
    stats_.save_ns_max = std::max(stats_.save_ns_max, dt);
  }

  // The size of the revision just written (its tiles file and manifest).
  std::uint64_t revision_bytes() const {
    std::uint64_t n = 0;
    const std::string dir = md_.path() + "/" + map_dir_detail::rev_name(next_seq_ - 1);
    for (const char* f : {"/tiles.rvmap", "/manifest"}) {
      struct stat st;
      if (::stat((dir + f).c_str(), &st) == 0) n += static_cast<std::uint64_t>(st.st_size);
    }
    return n;
  }

  KeeperConfig cfg_;
  GreyDecoder* decoder_;
  KeyframeDescriber* describer_;
  SpscRing<KeyFrameSlot>* frames_;
  SpscRing<KeepMsg>* out_;
  SpscRing<ImuMsg>* imu_ = nullptr;
  AttitudeTrack att_;
  std::unique_ptr<KeyFrameSlot[]> hist_;
  std::size_t head_ = 0, count_ = 0;
  std::vector<unsigned char> grey_;
  MapDir md_;
  RevisionInfo info_;
  std::unique_ptr<LiveCorrector> live_;
  static constexpr std::int64_t kAnchorMaxAgeNs = 90000000000LL;  // a sighting waits at most this long for a station (the rover keeps driving: the odometry's drift since)
  HomeAnchor pending_anchor_;
  bool have_anchor_ = false;
  FixSlot* fix_slot_ = nullptr;
  const FrameOrigin* frame_shift_ = nullptr;
  double pend_c_[3] = {0, 0, 0};
  bool pend_ = false, pend_redrawn_ = false;
  bool open_ = false, saved_once_ = false;
  bool have_floors_ = false;
  float floors_[4] = {0, 0, 0, 0};
  std::uint64_t next_seq_ = 1, saved_revision_ = 0, saved_map_revision_ = 0;  // the last: the layers' changes count too
  std::uint32_t next_station_ = 0, next_kf_ = 0;
  std::string last_error_;
  std::string name_;
  KeeperStats stats_;
  bool views_dirty_ = false;             // view keyframes are on disk that no committed revision lists yet
  std::int64_t last_view_commit_ns_ = 0;
  // the rest check and the rest record
  RestArm rest_;
  FeatureSet rest_saved_;
  bool rest_saved_ok_ = false, rest_done_ = true, outcome_pending_ = false, abandoned_ = false;
  std::int64_t rest_t0_ = 0, rest_try_ns_ = 0, rest_frame_ns_ = -1;
  int rest_attempts_ = 0, rest_differ_ = 0;
  RestOutcome outcome_;
  std::string rest_block_ = "nothing tried";  // what kept the check from a frame, for the log
  const RoverdWitness* roverd_ = nullptr;
  std::function<bool()> trusted_;
};

// The corrector's run record as a RunExtras that asks the keeper for the corrector each time (the keeper drops it when a station cannot be kept).
class LiveExtras : public RunExtras {
 public:
  explicit LiveExtras(Keeper* k) : keeper_(k) {}
  std::vector<std::pair<std::string, std::string>> extras_begin(const std::string& dir) override {
    LiveCorrector* l = keeper_ != nullptr ? keeper_->live() : nullptr;
    return l != nullptr ? l->extras_begin(dir) : std::vector<std::pair<std::string, std::string>>();
  }
  std::vector<std::pair<std::string, std::string>> extras_end() override {
    LiveCorrector* l = keeper_ != nullptr ? keeper_->live() : nullptr;
    return l != nullptr ? l->extras_end() : std::vector<std::pair<std::string, std::string>>();
  }

 private:
  Keeper* keeper_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_STATION_KEEPER_HPP
