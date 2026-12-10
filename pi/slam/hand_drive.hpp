// pi/slam/hand_drive.hpp: a hand drive as an episode (rover-bot#46, docs/2026-12-10-mapping-while-driven.md): the mapper has been drawing and keeping
// views while a person (or anything but the explorer) moves the rover. This class makes it SAID and RECORDED, with the least new mechanism:
//   * the STATUS: while an episode lasts, text for MapStatus ("mapping (driven by hand): 3 keyframes, 31 tiles, 2.7 m") that the explore service
//     shows in end_text while no run is on (ExploreService::set_note), and a line in the log at the start, at each keyframe and at the end;
//   * the RECORDING: the episode begins and ends the same recording a run does, through the same RunObserver (run_recording.hpp RunRecorder: the
//     directory, the pre-roll of a few seconds, the budget, run.txt, odom.csv, the home marker's files). run.txt says started_by "hand drive".
// An episode begins when the rover moves (or a view keyframe is made) while no run is on, and ends idle_s (20 s) after the last motion or when a run
// begins (this class is the observer the explore service tells, and passes everything on to the real one).
// rs-map's thread only. No allocation after construction except the strings the recorder makes at an episode's start and end (twice an episode).
#ifndef ROVER_SLAM_HAND_DRIVE_HPP
#define ROVER_SLAM_HAND_DRIVE_HPP

#include <cstdint>
#include <cstdio>
#include <string>

#include "map_command_wire.hpp"
#include "run_observer.hpp"

namespace rover {
namespace slam {

struct HandDriveConfig {
  bool enabled = true;
  double idle_s = 20.0;      // an episode ends this long after the last motion
  double start_motion_s = 1.0;  // motion this recent starts one
};

// What the episode needs to know each pass (rs-map).
struct HandDriveIn {
  std::int64_t now_ns = 0;
  bool free = true;                  // no run is on
  std::int64_t last_motion_ns = 0;   // the newest moving pose (view_keyframe.hpp), 0 = none
  std::uint64_t views = 0;           // view keyframes made so far (the rule's requests)
  std::uint64_t kept = 0;            // of them kept and announced (the keeper's)
  std::uint64_t tiles = 0;           // the map's tiles
  double path_m = 0;                 // driven while free
  std::uint64_t stations = 0;        // stations completed while free
};

class HandDrive : public RunObserver {
 public:
  explicit HandDrive(const HandDriveConfig& cfg) : cfg_(cfg) { note_[0] = '\0'; }

  // The real recorder (run_recording.hpp RunRecorder), or null: no recording. Before the threads start.
  void set_inner(RunObserver* inner) { inner_ = inner; }

  // The explore service's own calls (a run begins and ends): passed on; an episode in progress ends first, so the recorder holds one at a time.
  std::string run_begin(const RunBegin& b, std::string* note) override {
    if (active_) end(b.boot_ns, "a run began");
    return inner_ != nullptr ? inner_->run_begin(b, note) : std::string();
  }
  void run_end(const RunEnd& e) override {
    if (inner_ != nullptr) inner_->run_end(e);
  }

  // One pass. Cheap when nothing is going on (a few comparisons).
  void step(const HandDriveIn& in) {
    if (!cfg_.enabled) return;
    const bool moved_recently = in.last_motion_ns != 0 && in.now_ns - in.last_motion_ns <= static_cast<std::int64_t>(cfg_.start_motion_s * 1e9);
    if (!active_) {
      if (in.free && (moved_recently || in.views != views0_seen_)) begin(in);
      views0_seen_ = in.views;
      return;
    }
    if (!in.free) {
      end(in.now_ns, "a run began");
      return;
    }
    if (in.views != views_seen_) {
      views_seen_ = in.views;
      std::fprintf(stderr, "roverslam: mapping (driven by hand): view keyframe %llu\n", static_cast<unsigned long long>(in.views - views0_));
    }
    const bool idle = in.last_motion_ns == 0 || in.now_ns - in.last_motion_ns >= static_cast<std::int64_t>(cfg_.idle_s * 1e9);
    if (idle) {
      end_with(in, "the rover stopped moving");
      return;
    }
    update_note(in);
  }

  // roverslam is ending: an episode under way ends (and its recording is closed).
  void finish(std::int64_t now_ns) { end(now_ns, "roverslam ended"); }

  bool active() const { return active_; }
  // The text for the status ("" when no episode is on). Changes only when a count does.
  const char* note() const { return note_; }
  std::uint64_t episodes() const { return episodes_; }
  const std::string& recording_dir() const { return dir_; }

 private:
  void begin(const HandDriveIn& in) {
    active_ = true;
    ++episodes_;
    t0_ = in.now_ns;
    views0_ = views_seen_ = in.views;
    kept0_ = in.kept;
    path0_ = in.path_m;
    stations0_ = in.stations;
    std::fputs("roverslam: mapping (driven by hand): the rover moves and no run is on; the floor, the obstacles and keyframes are kept\n", stderr);
    dir_.clear();
    if (inner_ != nullptr) {
      RunBegin rb;
      rb.boot_ns = in.now_ns;
      rb.by_command = false;
      rb.hand = true;
      std::string note;
      dir_ = inner_->run_begin(rb, &note);
      if (dir_.empty()) std::fprintf(stderr, "roverslam: this hand drive is not recorded%s%s\n", note.empty() ? "" : ": ", note.c_str());
    }
    update_note(in);
  }

  void end_with(const HandDriveIn& in, const char* why) {
    last_in_ = in;
    end(in.now_ns, why);
  }

  void end(std::int64_t now_ns, const char* why) {
    if (!active_) return;
    active_ = false;
    note_[0] = '\0';
    note_key_ = 0;
    char text[map_wire::kMaxText + 1];
    std::snprintf(text, sizeof text, "hand drive ended (%s): %llu keyframes, %.1f m", why, static_cast<unsigned long long>(last_in_.kept - kept0_),
                  last_in_.path_m - path0_);
    std::fprintf(stderr, "roverslam: mapping (driven by hand): ended (%s): %llu keyframes kept, %llu tiles, %.1f m driven, %llu stations%s%s\n", why,
                 static_cast<unsigned long long>(last_in_.kept - kept0_), static_cast<unsigned long long>(last_in_.tiles), last_in_.path_m - path0_,
                 static_cast<unsigned long long>(last_in_.stations - stations0_), dir_.empty() ? "" : ", recorded in ", dir_.c_str());
    if (inner_ != nullptr && !dir_.empty()) {
      RunEnd re;
      re.boot_ns = now_ns;
      re.end = map_wire::kEndDone;
      re.end_name = "hand_drive";
      re.text = text;
      re.elapsed_s = static_cast<double>(now_ns - t0_) * 1e-9;
      re.path_m = last_in_.path_m - path0_;
      re.stations = last_in_.stations - stations0_;
      inner_->run_end(re);
    }
    dir_.clear();
  }

  void update_note(const HandDriveIn& in) {
    last_in_ = in;
    const std::uint64_t key = (in.kept << 40) ^ (in.tiles << 16) ^ static_cast<std::uint64_t>(in.path_m * 2.0);  // (changes with a count; the path at 0.5 m)
    if (key == note_key_ && note_[0] != '\0') return;
    note_key_ = key;
    std::snprintf(note_, sizeof note_, "mapping (driven by hand): %llu keyframes, %llu tiles, %.1f m",
                  static_cast<unsigned long long>(in.kept - kept0_), static_cast<unsigned long long>(in.tiles), in.path_m - path0_);
  }

  HandDriveConfig cfg_;
  RunObserver* inner_ = nullptr;
  bool active_ = false;
  std::int64_t t0_ = 0;
  std::uint64_t views0_ = 0, views_seen_ = 0, views0_seen_ = 0, kept0_ = 0, stations0_ = 0, episodes_ = 0, note_key_ = 0;
  double path0_ = 0;
  HandDriveIn last_in_;
  std::string dir_;
  char note_[map_wire::kMaxText + 1];
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_HAND_DRIVE_HPP
