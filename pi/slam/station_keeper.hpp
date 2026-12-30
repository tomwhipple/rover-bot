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
// clean) when the map has changed since the last. Between those (rover-bot#198: the rover is powered off at the switch, so a clean
// shutdown is the exception):
//   - while the rover moves, a revision every kDriveCommitNs (30 s) when the map has changed since the last one (driven by hand: at once; in a
//     run: at its next stop, so as not to hold the explorer's intents for the fsyncs). The stations of a run and a hand drive's view keyframes
//     commit as well. A power cut while driving loses about that much;
//   - the SETTLE SAVE: when the rover has stood still for kSettleNs (3 s) after it moved, and no run is on (the end of every run, the end of
//     a hand drive), a revision and the rest record for it (rest_check.hpp), so that the next start, after a power cut, can check the view
//     against it as a clean continue does (start_rule.hpp).
// Each revision is written as map_dir.hpp says (complete or not there: a cut in mid-write leaves the previous revision whole), and the rest
// record names its frame by size and CRC, so a cut between its two files leaves no record rather than a wrong one.
// Neither of the two is made while the map's pose is unverified (a continued map not yet checked): a guess never becomes the next start's evidence.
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
#include "floor_model_store.hpp"
#include "live_correction.hpp"
#include "map_dir.hpp"
#include "map_service.hpp"
#include "recording_mount.hpp"
#include "station_mount.hpp"
#include "rest_check.hpp"
#include "spsc_ring.hpp"
#include "station_publisher.hpp"

namespace rover {
namespace slam {

constexpr std::size_t kHistory = 224;  // frames kept: 15 s at the camera's 15 a second
constexpr std::size_t kMaxFullGrey = static_cast<std::size_t>(1280) * 960;
constexpr std::int64_t kViewFrameWindowNs = 80000000;   // a view keyframe's frame is the one in the history within this of the pose's (it is the same frame's time)
constexpr std::int64_t kViewCommitNs = 10000000000LL;   // view keyframes commit the map at most this often (the pause commits the rest)
constexpr std::int64_t kDriveCommitNs = 30000000000LL;  // while the rover moves, a changed map is committed at least this often
constexpr std::int64_t kSettleNs = 3000000000LL;        // standing this long after a move, with no run on: the settle save
constexpr std::int64_t kSettleRetryNs = 500000000LL;    // its rest record is tried again this often (the head not yet steady) ...
constexpr std::int64_t kSettleGiveUpNs = 15000000000LL; // ... for this long after its revision
constexpr std::int64_t kSettleSteadyNs = 1500000000LL;  // its frame: the head's pan steady this long before it (a sweep's servo settles)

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
  // rover-bot#198 (start_rule.hpp):
  bool have_ref = true;                 // false: no rest record to compare with; the check only waits out the home window (home_window_ns > 0)
  std::string no_ref_why;               // ... and why there is none
  std::int64_t home_window_ns = 0;      // > 0: the home marker may place the rover this long from the first pass; a view that differs waits for it
  bool after_cut = false;               // the map was not closed cleanly: for the words
};

// What the check came to, for rs-map's loop to act on (once). kMeasured: the pose was measured (a home fix) or vouched for while the check ran.
// kStill: the view had nothing to check and roverd's evidence says nothing moved the rover since the save (rest_check.hpp, the no-motion rule).
struct RestOutcome {
  enum Kind { kNone, kAgree, kDiffer, kNoView, kMeasured, kStill } kind = kNone;
  std::string text;  // the numbers and the rule applied, in words
  bool new_on_differ = false;
  std::string how;
  bool after_cut = false;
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
  std::uint64_t drive_commits = 0, settle_saves = 0, rest_records = 0;  // the interval's commits while moving, the settle saves, the rest records written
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
      carried_floor_ = loaded->floor_model;  // kept by every revision of a run with no camera floor (one with it saves its own)
    }
    // The mount: a new map's is the settings'; a saved map keeps its own, and one saved before the manifests said it gets the one it was made with
    // (recording_mount.hpp saved_map_mount), so the next revision says it.
    if (have_mount_ && info_.mount.empty()) info_.mount = loaded != nullptr ? saved_map_mount(MountLines(), loaded->info.saved_wall_ns, mount_, nullptr) : mount_;
    // This run's stations say this run's mount (on_station, at the first: a run that makes none adds no mount): the map's own (0), or another
    // mount the map keeps beside it (an old map continued on another head: map_dir.hpp StationRow mount_id, rover-bot#164). The saved stations
    // keep theirs; a map with no per-station lines gets the new-head hint's (station_mount.hpp station_mounts), written from the next revision on.
    run_mount_known_ = false;
    run_mount_id_ = 0;
    if (have_mount_ && loaded != nullptr) {
      std::size_t hinted = 0;
      const std::vector<MountLines> m = station_mounts(info_, info_.mount, mount_, &hinted);
      if (hinted > 0) {
        for (std::size_t k = 0; k < info_.stations.size(); ++k)
          if (info_.stations[k].stamp_wall_ns >= kNewHeadFromWallNs && same_mount_lines(m[k], mount_)) info_.stations[k].mount_id = mount_id_for(&info_, mount_);
        std::fprintf(stderr, "roverslam: %zu of the saved map's %zu stations were taken after the head change (2026-12-14) on an old-mast map that says no "
                             "station's mount: taken as of this head\n", hinted, info_.stations.size());
      }
    }
    if (loaded != nullptr && !loaded->info.mount_note.empty())
      std::fprintf(stderr, "roverslam: warning: the saved map's camera mounts: %s\n", loaded->info.mount_note.c_str());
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
    if (live_ && live_->stats().own_camera_stations > 0)
      std::fprintf(stderr, "roverslam: %llu of the saved map's %zu stations were taken with another camera mount: matched through their own\n",
                   static_cast<unsigned long long>(live_->stats().own_camera_stations), info_.stations.size());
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
  const std::vector<StationRow>& station_rows() const { return info_.stations; }

  // ---- where the rover is (rest_check.hpp) ----
  void arm_rest_check(const RestArm& a) {
    rest_ = a;
    rest_done_ = !a.armed;
    rest_t0_ = 0;
    rest_attempts_ = rest_differ_ = rest_blank_ = 0;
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

  // Whether a run is on (the explore service's; a run's stops are not its end: its stations save). Set by the app; unset: never.
  void set_busy(std::function<bool()> f) { busy_ = std::move(f); }

  // StationHandler: rs-map's loop, every pass. Compares the first frame at rest with the saved one; saves while driving and when the rover settles.
  void on_idle(const Mapper& m, const PoseIn& last_pose, bool have_last, std::int64_t now) override {
    if (!rest_done_ && rest_.armed) rest_step(m, last_pose, have_last, now);
    if (open_ && !abandoned_) save_step(m, last_pose, have_last, now);
  }

  // The interval commit while moving and the settle save (the file's head comment). Public for the tests; on_idle calls it.
  void save_step(const Mapper& m, const PoseIn& last, bool have_last, std::int64_t now) {
    if (stats_.saves != saves_seen_) {  // a commit since the last pass (a station's, a view's, ours): the interval counts from it
      saves_seen_ = stats_.saves;
      last_commit_now_ = now;
    }
    if (!have_last) return;
    if (trusted_ && !trusted_()) {  // an unverified pose: nothing of it becomes a revision here (the stations of a run still save, as before)
      still_since_ = 0;
      return;
    }
    const bool moving = last.driven || std::fabs(last.v) > 0.02 || std::fabs(last.w) > 0.05;
    const bool busy = busy_ && busy_();
    if (moving) {
      moved_ = true;
      still_since_ = 0;
      settle_commit_now_ = 0;
      if (last_commit_now_ == 0) last_commit_now_ = now;  // (the interval counts from the first move of the process)
    }
    // The interval: a changed map at least every kDriveCommitNs while the rover is on the move. Driven by hand (or pushed), at once; in a run, at
    // its next stop (a look, a pivot, a station: every few seconds), because a commit on rs-map in mid-leg would hold the explorer's intents
    // for its fsyncs, and the firmware stops the wheels after 300 ms without one.
    if (moved_ && last_commit_now_ != 0 && now - last_commit_now_ >= kDriveCommitNs && (moving ? !busy : busy) && dirty(m)) {
      drain_frames();
      const std::uint64_t fails = stats_.save_failures;
      commit(m, last, have_last, false);
      if (stats_.save_failures == fails) ++stats_.drive_commits;
      last_commit_now_ = now;
      saves_seen_ = stats_.saves;
    }
    // A revision of this run that has no rest record (a station made from a stop, a view, committed after the last settle save): the next start
    // could not check it, so it is settled again (once: a give-up stands until the next commit).
    const std::uint64_t newest = next_seq_ - 1;
    const bool unrecorded = saved_once_ && settle_commit_now_ == 0 && newest != rest_seq_ && newest != gave_up_seq_;
    if (moving || !(moved_ || unrecorded || settle_commit_now_ != 0)) return;
    if (still_since_ == 0) still_since_ = now;
    if (now - still_since_ < kSettleNs || busy) return;
    drain_frames();
    if (settle_commit_now_ == 0 && next_seq_ < 2 && !dirty(m)) {  // a new map with nothing in it yet: nothing to keep
      moved_ = false;
      return;
    }
    if (settle_commit_now_ == 0) {  // the revision, always a new one: its manifest's last pose is the pose the rest record is taken at
      const std::uint64_t fails = stats_.save_failures;
      commit(m, last, have_last, false);
      saves_seen_ = stats_.saves;
      last_commit_now_ = now;
      if (stats_.save_failures != fails) {
        moved_ = false;
        gave_up_seq_ = next_seq_ - 1;
        return;
      }
      ++stats_.settle_saves;
      settle_commit_now_ = now;
      settle_try_now_ = 0;
    }
    if (settle_try_now_ != 0 && now - settle_try_now_ < kSettleRetryNs) return;
    settle_try_now_ = now;
    const bool quiet_skip = now - settle_commit_now_ < kSettleGiveUpNs;  // (the log says it once, when it gives up)
    if (write_rest(m, last, have_last, "settle", quiet_skip, kSettleSteadyNs) || !quiet_skip) {
      if (rest_seq_ != next_seq_ - 1) gave_up_seq_ = next_seq_ - 1;
      moved_ = false;
      settle_commit_now_ = 0;
    }
  }

  // The rest check, one pass (on_idle).
  void rest_step(const Mapper& m, const PoseIn& last_pose, bool have_last, std::int64_t now) {
    if (rest_t0_ == 0) rest_t0_ = now;
    drain_frames();
    const bool window = rest_.home_window_ns > 0;
    if (window && trusted_ && trusted_())  // the home marker's fix (or the operator) measured the pose meanwhile: that decides
      return finish_rest(RestOutcome::kMeasured, held_ ? held_text_ : "the pose was measured before the views were compared");
    if (held_) {  // a verdict that waits for the home window
      if (now - rest_t0_ >= rest_.home_window_ns) finish_rest(held_kind_, held_text_);
      return;
    }
    if (!rest_.have_ref) {  // nothing to compare: only the home marker can place the rover
      if (!window || now - rest_t0_ >= rest_.home_window_ns) {
        char b[64];
        std::snprintf(b, sizeof b, "; the home marker did not place the rover within %.0f s", static_cast<double>(rest_.home_window_ns) / 1e9);
        return finish_rest(RestOutcome::kNoView, "no saved view to compare (" + rest_.no_ref_why + ")" + (window ? b : ""));
      }
      return;
    }
    if (now - rest_t0_ > kRestDeadlineNs)
      return finish_or_hold(RestOutcome::kNoView, "no frame at rest near the saved pan within 30 s of the start (last obstacle: " + rest_block_ + ")", now);
    if (now - rest_try_ns_ < kRestEveryNs) return;
    if (decoder_ == nullptr || describer_ == nullptr) return finish_or_hold(RestOutcome::kNoView, "this build has no JPEG decoder or ORB to compare frames", now);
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
        return finish_or_hold(RestOutcome::kNoView, "the saved rest frame cannot be read", now);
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
    // The no-motion rule (rest_check.hpp view_has_nothing_to_check): every attempt had nothing to check, and roverd's evidence, as of this
    // last one, covers the whole time since the save.
    const bool blank = view_has_nothing_to_check(v.m, rest_.params);
    if (blank) ++rest_blank_;
    if (++rest_differ_ >= kRestDifferAttempts) {
      std::string guard;  // (a restart of roverd must show in the evidence: continuity_excludes_restart)
      if (rest_blank_ == rest_differ_ && c == Continuity::kContinuous && continuity_excludes_restart(rest_.rec, *roverd_, &guard))
        return finish_rest(RestOutcome::kStill, "the no-motion rule: roverd ran on since the save and relayed no command, and the view has nothing to check (" + text + ")");
      if (blank && !guard.empty()) text += "; the view has nothing to check, and " + guard + ": no motion is not trusted";
      else if (blank) text += "; the view has nothing to check, and roverd's evidence does not cover the time since the save: no motion is not trusted";
      return finish_or_hold(RestOutcome::kDiffer, text, now);
    }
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
    if (have_mount_ && !run_mount_known_) {  // (the first station of the run: start says why here)
      run_mount_id_ = mount_id_for(&info_, mount_);
      run_mount_known_ = true;
    }
    row.mount_id = run_mount_id_;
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
      // The re-anchor's ledger (map_ledger.hpp): what was drawn since the last station is an epoch between that station and this one. Only where the
      // corrector applies (main.cpp gives the mapper a ledger only then).
      if (applies && mapper.ledger_on()) live_->close_epoch(&mapper, st, frame_shift_);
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
        if (cr.redraw) {  // the map already drawn follows the stations: re-anchored (the ledger's epochs) or drawn again from the sweeps
          const bool re = live_->config().reanchor;
          const std::int64_t r0 = boot_ns();
          redrawn = re ? live_->reanchor(&mapper) : live_->redraw(&mapper);
          if (re && redrawn) {
            const MapLedger* lg = mapper.ledger();
            std::fprintf(stderr, "roverslam: station %u: the map re-anchored: %llu of %llu epochs moved (a station by up to %.3f m), %llu cells rewritten, %.1f ms\n", st.id,
                         static_cast<unsigned long long>(lg->stats().epochs_moved), static_cast<unsigned long long>(lg->epochs()), lg->stats().max_cell_move_m,
                         static_cast<unsigned long long>(lg->stats().cells_written), static_cast<double>(boot_ns() - r0) / 1e6);
          }
          if (!redrawn) {
            ++stats_.redraw_failures;
            last_error_ = re ? "the map could not be re-anchored (no ledger, the ledger full, or the moved map did not fit the tiles)" : "the redrawn map did not fit the tiles";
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
  // A station begun right after may take the same frame for its pan-0 keyframe: on_station chooses from the whole history, so that a station
  // never loses that keyframe or takes a blurrier frame because a view has this one (rover-bot#327).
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
  // The newest revision this run wrote, as its manifest numbers it (seq; a rest record names it), or 0 when it wrote none.
  std::uint64_t newest_seq() const { return next_seq_ > 1 ? next_seq_ - 1 : 0; }

  const std::string& last_error() const { return last_error_; }

  // The corrector (live_correction.hpp), or null. Set before start(); start() puts the saved map's graph into it (and drops it when it
  // cannot: this run then has no corrections).
  void set_live(std::unique_ptr<LiveCorrector> l) { live_ = std::move(l); }
  // Where the corrector's pose fixes go for the filter (fix_slot.hpp; not owned; null: none are sent).
  void set_fix_slot(FixSlot* s) { fix_slot_ = s; }
  // The map frame's home-marker shift (MapWorker::frame_shift(); read on rs-map, where the worker changes it): put on the rows of the stations saved.
  void set_frame_shift(const FrameOrigin* s) { frame_shift_ = s; }
  // The camera's mount from the settings (recording_mount.hpp mount_lines): a NEW map's manifest says it (map_dir.hpp RevisionInfo mount); a saved
  // map's own stays. Set before start().
  void set_mount(const MountLines& m) {
    mount_ = m;
    have_mount_ = true;
  }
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

  // State's pan at the exposure of a frame (the head's pan then, lag taken off), when it was steady over the `window_ns` before (the head does
  // not move between two frames that are compared). Sampled every 0.1 s, so that a sweep out and back within the window is seen.
  bool steady_pan(const Mapper& m, std::int64_t frame_ns, double* pan, std::int64_t window_ns = 300000000LL) const {
    double a = 0;
    const std::int64_t t = frame_ns - cfg_.pan_lag_ns;
    if (!m.pan_at_time(t, &a)) return false;
    for (std::int64_t back = 100000000LL; back <= window_ns; back += 100000000LL) {
      double b = 0;
      if (!m.pan_at_time(t - back, &b) || std::fabs(a - b) > 0.5) return false;
    }
    *pan = a;
    return true;
  }

  void finish_rest(RestOutcome::Kind k, const std::string& text) {
    rest_done_ = true;
    held_ = false;
    outcome_.kind = k;
    outcome_.text = text;
    outcome_.new_on_differ = rest_.new_on_differ;
    outcome_.how = rest_.how;
    outcome_.after_cut = rest_.after_cut;
    outcome_pending_ = true;
  }
  // A view that differs (or none to compare) while the home marker may still place the rover: the verdict waits for the window's end.
  void finish_or_hold(RestOutcome::Kind k, const std::string& text, std::int64_t now) {
    if (rest_.home_window_ns > 0 && now - rest_t0_ < rest_.home_window_ns) {
      held_ = true;
      held_kind_ = k;
      held_text_ = text;
      return;
    }
    finish_rest(k, text);
  }

  // Whether the map has changed since its newest revision (this run's, or the loaded one).
  bool dirty(const Mapper& m) const {
    if (views_dirty_) return true;
    if (saved_once_) return m.grid().revision() != saved_revision_ || m.map_revision() != saved_map_revision_;
    return m.grid().revision() != saved_revision_ && (m.grid().tiles() > 0 || !info_.stations.empty());
  }

  // The rest record of the revision just saved: the newest steady frame, the head's pan, the pose and what roverd said. Only when the pose is
  // trusted and the rover stands. Best effort: a failure is a line in the log and the next start begins a new map. True when written.
  // `quiet`: a skip for a reason that may pass (the head not steady yet) is not logged: the caller tries again.
  // `steady_ns`: how long the head's pan must have been steady before the frame.
  // What roverd said goes in only when it was already so at the pose's and the frame's time (RoverdWitness::unchanged_since). The camera can stop
  // while States come on: a drive then is in roverd's count and not in the pose, and the newest count beside the old pose would vouch for a place
  // the rover has left. The pose and the frame are kept either way: they belong together, and the next start compares the view on the tight bound.
  bool write_rest(const Mapper& m, const PoseIn& last, bool have_last, const char* how, bool quiet = false, std::int64_t steady_ns = 300000000LL) {
    const auto skip = [&](const char* why) {
      if (!quiet) std::fprintf(stderr, "roverslam: no rest record with this save (%s): the next start will not be able to check the view\n", why);
      return false;
    };
    if (!open_ || next_seq_ < 2) return false;
    if (count_ == 0) return skip("no camera frame was kept");
    if (!have_last) return skip("no pose yet");
    if (trusted_ && !trusted_()) return skip("the pose of this run is not verified");
    if (last.driven || std::fabs(last.v) > 0.02 || std::fabs(last.w) > 0.05) return skip("the rover was moving");
    for (std::size_t k = 0; k < count_ && k < 30; ++k) {  // the newest frames first, a couple of seconds back at most
      const KeyFrameSlot& f = hist_[(head_ + count_ - 1 - k) % kHistory];
      double pan = 0;
      if (!steady_pan(m, f.sensor_boot_ns, &pan, steady_ns)) {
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
      const bool seen = roverd_ != nullptr && roverd_->have;
      if (seen && roverd_->unchanged_since(std::min(last.t_ns, f.sensor_boot_ns))) {
        r.have_roverd = true;
        r.roverd_synced = roverd_->synced;
        r.roverd_seq = roverd_->seq;
        r.roverd_intent_seq = roverd_->intent_seq;
        r.roverd_source_ns = roverd_->source_ns;
        r.roverd_hz = roverd_->hz;
        r.roverd_instance = roverd_->instance;
        r.roverd_motion_commands = roverd_->motion_commands;
      }
      r.how = how;
      r.have_jpeg = true;
      r.jpeg_size = f.size;
      r.jpeg_crc = crc32(f.data, f.size);
      std::string err;
      const std::string t = r.to_text();
      // The frame first, the record second (the record is what a load reads first, and it names the frame): each file is replaced whole, and
      // the directory is synced so that a record said to be written survives a power cut straight after.
      if (!map_dir_detail::atomic_write(md_.path() + "/rest.jpg", f.data, f.size, &err) || !map_dir_detail::atomic_write(md_.path() + "/rest.txt", t.data(), t.size(), &err) ||
          !map_dir_detail::sync_dir(md_.path())) {
        std::fprintf(stderr, "roverslam: warning: the rest record was not written (%s): the next start begins a new map\n", err.empty() ? "the directory cannot be synced" : err.c_str());
        return false;
      }
      ++stats_.rest_records;
      rest_seq_ = r.revision;
      std::fprintf(stderr, "roverslam: rest record for revision %llu (%s): pan %+.1f deg, pose x %.2f y %.2f heading %.0f deg%s\n", static_cast<unsigned long long>(r.revision), how,
                   r.pan_left_deg, r.x, r.y, r.heading * 180.0 / 3.14159265358979323846,
                   seen && !r.have_roverd ? "; without roverd's evidence (it relayed a command, or started, after the pose or its frame)" : "");
      return true;
    }
    return false;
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
      const double var_p = std::max(last_pose.cov[0], last_pose.cov[4]), var_h = last_pose.cov[8];
      info_.have_last_sd = std::isfinite(var_p) && std::isfinite(var_h);
      info_.last_sd_m = info_.have_last_sd ? std::sqrt(std::max(var_p, 0.0)) : 0.0;  // (what a start that goes on with this map starts the filter with)
      info_.last_sd_rad = info_.have_last_sd ? std::sqrt(std::max(var_h, 0.0)) : 0.0;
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
    // The camera's learnt floor model as it stands (floor_model_store.hpp): the next start that continues this revision begins from it. A run
    // with no camera floor keeps the model the map was loaded with.
    const std::vector<unsigned char> floor_bytes = mapper.floor() != nullptr ? floor_model_bytes(mapper.floor()->model()) : carried_floor_;
    if (md_.commit(&info_, refs.data(), refs.size(), &surf_refs, &stuck_refs, mapper.surface_grid() != nullptr ? mapper.surface_grid()->revision() : 0,
                   mapper.stuck_grid() != nullptr ? mapper.stuck_grid()->revision() : 0, &floor_bytes)) {
      ++next_seq_;
      ++stats_.saves;
      saved_once_ = true;
      views_dirty_ = false;  // (the revision lists every keyframe kept so far)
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
    for (const char* f : {"/tiles.rvmap", "/manifest", "/floor.rvfm"}) {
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
  MountLines mount_;  // set_mount
  bool have_mount_ = false;
  std::uint32_t run_mount_id_ = 0;  // this run's mount's id in info_ (at its first station)
  bool run_mount_known_ = false;
  std::vector<unsigned char> carried_floor_;  // the continued map's floor model's bytes (saved again by a run with no camera floor)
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
  int rest_attempts_ = 0, rest_differ_ = 0, rest_blank_ = 0;  // (rest_blank_: the differing attempts with nothing to check)
  RestOutcome outcome_;
  std::string rest_block_ = "nothing tried";  // what kept the check from a frame, for the log
  const RoverdWitness* roverd_ = nullptr;
  std::function<bool()> trusted_;
  bool held_ = false;                    // a verdict waits for the home window (finish_or_hold)
  RestOutcome::Kind held_kind_ = RestOutcome::kNone;
  std::string held_text_;
  // the interval commit and the settle save (save_step; on_idle's clock)
  std::function<bool()> busy_;
  std::uint64_t saves_seen_ = 0;
  std::int64_t last_commit_now_ = 0, still_since_ = 0, settle_commit_now_ = 0, settle_try_now_ = 0;
  bool moved_ = false;                   // the rover moved since the last settle save
  std::uint64_t rest_seq_ = 0;           // the revision the last rest record written is for
  std::uint64_t gave_up_seq_ = 0;        // a settle save that could not write its record gave up on this revision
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
