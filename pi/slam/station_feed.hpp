// pi/slam/station_feed.hpp: the glue between the library and the station detector (station.hpp) for the replay
// tool: a ResultSink that hands each frame's pose to the detector and a StateTap that hands it every State's pan
// and range, in the order the mapper's feed (map_feed.hpp) takes them, and keeps the stations it finds. Both
// pass what they get on to a sink and a tap of their own, so the replay can feed the mapper and the detector
// from one run. roverslam's rs-map thread makes the same calls on the same events (map_service.hpp).
#ifndef ROVER_SLAM_STATION_FEED_HPP
#define ROVER_SLAM_STATION_FEED_HPP

#include <cstdint>
#include <cstdio>
#include <memory>
#include <vector>

#include "map_service.hpp"
#include "slam_lib.hpp"
#include "station.hpp"

namespace rover {
namespace slam {

// What the replay keeps of a station (not its sweep: the numbers that say what it is).
struct StationNote {
  std::uint32_t id = 0;
  std::int64_t t_stop_ns = 0, t_end_ns = 0;
  double x = 0, y = 0, heading = 0;
  double sd_x = 0, sd_y = 0, sd_heading = 0;
  float pan_min_deg = 0, pan_max_deg = 0;
  std::uint32_t samples = 0, readings = 0;
};

// Told of each station as it completes (before the feed lets go of it).
class StationListener {
 public:
  virtual ~StationListener() = default;
  virtual void on_station(const Station& s) = 0;
};

class StationFeed : public ResultSink, public StateTap {
 public:
  void set_listener(StationListener* l) { listener_ = l; }

  StationFeed(const StationConfig& cfg, ResultSink* next_sink, StateTap* next_tap)
      : det_(cfg), next_sink_(next_sink), next_tap_(next_tap) {}

  void on_result(const FrameResult& r) override {
    if (next_sink_ != nullptr) next_sink_->on_result(r);
    if (t0_ == 0) t0_ = r.t_ns;
    last_t_ = r.t_ns;
    if (!r.odom.valid) return;
    PoseIn p = pose_from(r.odom);
    p.t_ns = r.t_ns;
    det_.on_pose(p);
    collect();
  }
  void on_odom_event(const FrameResult& r, std::uint32_t events) override {
    if (next_sink_ != nullptr) next_sink_->on_odom_event(r, events);
  }

  void on_state(std::int64_t t_ns, const BusState& s) override {
    if (next_tap_ != nullptr) next_tap_->on_state(t_ns, s);
    det_.on_state(t_ns, s.have_pan, static_cast<double>(s.pan_applied_deg), s.have_range, static_cast<double>(s.range_cm));
    collect();
  }

  // The input ended: a sweep under way that had spanned enough is a station.
  void finish() {
    det_.finish(last_t_);
    collect();
  }

  const std::vector<StationNote>& stations() const { return notes_; }
  const StationDetector& detector() const { return det_; }

  // One line a station, then the counts.
  void print(std::FILE* f) const {
    const std::int64_t t0_ns = t0_;
    std::fprintf(f, "stations         %llu (%llu repeats of a place that was one, %llu stops with no wide sweep, %llu ended by the body moving, "
                    "%llu stops in all)\n",
                 static_cast<unsigned long long>(det_.stats().stations), static_cast<unsigned long long>(det_.stats().repeats),
                 static_cast<unsigned long long>(det_.stats().rests_no_sweep), static_cast<unsigned long long>(det_.stats().ended_by_motion),
                 static_cast<unsigned long long>(det_.stats().rests));
    for (const StationNote& s : notes_) {
      std::fprintf(f, "station %-3u      stopped %7.2f s, complete %7.2f s, at (%.3f, %.3f) m heading %.1f deg (sd %.0f mm %.0f mm %.1f deg), "
                      "pan %.0f..%.0f deg, %u samples with %u ranges\n",
                   s.id, static_cast<double>(s.t_stop_ns - t0_ns) * 1e-9, static_cast<double>(s.t_end_ns - t0_ns) * 1e-9, s.x, s.y,
                   s.heading * 180.0 / kPi, s.sd_x * 1e3, s.sd_y * 1e3, s.sd_heading * 180.0 / kPi, static_cast<double>(s.pan_min_deg),
                   static_cast<double>(s.pan_max_deg), s.samples, s.readings);
    }
  }

 private:
  void collect() {
    const Station* s = det_.pending();
    if (s == nullptr) return;
    StationNote n;
    n.id = s->id;
    n.t_stop_ns = s->t_stop_ns;
    n.t_end_ns = s->t_end_ns;
    n.x = s->x;
    n.y = s->y;
    n.heading = s->heading;
    n.sd_x = std::sqrt(s->cov[0]);
    n.sd_y = std::sqrt(s->cov[4]);
    n.sd_heading = std::sqrt(s->cov[8]);
    n.pan_min_deg = s->pan_min_deg;
    n.pan_max_deg = s->pan_max_deg;
    n.samples = s->n_sweep;
    for (std::uint32_t i = 0; i < s->n_sweep; ++i) n.readings += s->sweep[i].range_cm >= 0 ? 1u : 0u;
    notes_.push_back(n);
    if (listener_ != nullptr) listener_->on_station(*s);
    det_.clear_pending();
  }

  StationDetector det_;
  StationListener* listener_ = nullptr;
  ResultSink* next_sink_;
  StateTap* next_tap_;
  std::int64_t t0_ = 0, last_t_ = 0;
  std::vector<StationNote> notes_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_STATION_FEED_HPP
