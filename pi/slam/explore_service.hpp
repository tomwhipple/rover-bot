// pi/slam/explore_service.hpp: the explorer (explorer.hpp) as a stage of roverslam, and its way to the bus.
// Like the sonar mapper's (map_service.hpp) it has no zenoh and no clock of its own in here: the tests drive it
// with their own.
//
//   rs-core   puts each frame's pose (ExplorePoseMsg) into `pose_in()`: one small copy, no allocation, no wait
//   bus       BusIngest puts State, ControlState and Event messages into `bus_in()` (the same bytes the recorder gets)
//   rs-map    step(): takes both, feeds the Explorer, ticks it on the mapper's grid (the thread that writes the grid is
//             the one that reads it, so the planner needs no lock), and the Explorer's wishes are encoded here into
//             `out()` (ExploreOut: which topic and the bytes)
//   rs-bus    takes out() and puts each message on the bus (bus_source.hpp put_cmd), 5 ms at most behind
//
// The explorer is on the map thread because the map is there. Planning (a Dijkstra over at most a 200 x 200 cell
// box) takes some milliseconds, at stations and not per frame; the map thread's events wait for it in their ring
// (55 s deep), and rs-core, which makes the pose, never waits for it.
//
// The trace (`--explore-trace FILE`) is one CSV row each 100 ms while the run is on: for the tests and for looking
// at a run afterwards.
#ifndef ROVER_SLAM_EXPLORE_SERVICE_HPP
#define ROVER_SLAM_EXPLORE_SERVICE_HPP

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#include "boot_clock.hpp"
#include "explore_wire.hpp"
#include "explorer.hpp"
#include "frame_origin.hpp"
#include "messages.hpp"
#include "spsc_ring.hpp"

namespace rover {
namespace slam {

// What rs-core hands over for each frame: the pose and when it was made (boot clock).
struct ExplorePoseMsg {
  ExplorePose pose;
  std::int64_t rx_ns = 0;
};

enum ExploreOutKind : std::uint8_t { kOutTake = 1, kOutRelease = 2, kOutIntent = 3, kOutHome = 4 };

struct ExploreOut {
  std::uint8_t kind = 0;
  std::uint16_t len = 0;
  unsigned char data[explore_wire::kMaxOutBytes];
};

struct ExploreParts {
  bool enabled = false;
  bool exit_when_done = false;  // roverslam ends when the run does (a run for a test or a one-shot)
  ExploreConfig config;
  std::string trace_path;
  bool have_floors = false;  // the breakaway floors the run starts from (restored from the map, or the last saved ones): forward, reverse, pivot left, pivot right
  float floors[4] = {0, 0, 0, 0};
};

class ExploreService : private ExploreSink {
 public:
  explicit ExploreService(const ExploreParts& parts, std::size_t bus_cap = 256, std::size_t pose_cap = 64, std::size_t out_cap = 256)
      : explorer_(parts.config, this), bus_(bus_cap), pose_(pose_cap), out_(out_cap) {
    if (parts.have_floors) explorer_.set_floors(parts.floors);
    std::snprintf(id_, sizeof id_, "%s", parts.config.controller_id);
    std::snprintf(label_, sizeof label_, "%s", parts.config.label);
    if (!parts.trace_path.empty()) {
      trace_ = std::fopen(parts.trace_path.c_str(), "w");
      if (trace_ != nullptr) {
        std::fputs("t_s,phase,x,y,heading,v,w,flags,range_cm,pan,cmd_lin,cmd_ang,legs,stations,stucks,holding\n", trace_);
      } else {
        std::fprintf(stderr, "roverslam: cannot write the explore trace %s\n", parts.trace_path.c_str());
      }
    }
  }
  ~ExploreService() override {
    if (trace_ != nullptr) std::fclose(trace_);
  }
  ExploreService(const ExploreService&) = delete;
  ExploreService& operator=(const ExploreService&) = delete;

  SpscRing<BusMsg>& bus_in() { return bus_; }            // producer: BusIngest
  SpscRing<ExplorePoseMsg>& pose_in() { return pose_; }  // producer: rs-core
  SpscRing<ExploreOut>& out() { return out_; }           // consumer: the bus thread

  void set_clock(ClockFn c) { explorer_.set_clock(c); }
  // The map's layers (read by the planner as a soft cost) and where a STUCK or blocked leg is marked (the mapper's stuck layer). Before
  // the thread starts; all of it is rs-map's.
  void set_layers(const TileGrid* surface, const TileGrid* stuck) { explorer_.set_layers(surface, stuck); }
  void set_stuck_sink(void (*mark)(void*, double, double, double), void* ctx) {
    stuck_mark_ = mark;
    stuck_ctx_ = ctx;
  }
  // The filter's frame in the map's (rs-map's thread, the one that steps this): the saved map's origin, and after each correction C o O.
  void set_frame(const FrameOrigin& f, bool changed) {
    frame_ = f;
    if (changed) frame_dirty_ = true;
  }
  // Whether the wall clock is synchronised (the bus thread keeps this up to date); goes into the Headers.
  void set_synced(bool s) { synced_.store(s, std::memory_order_relaxed); }
  // Asks the run to end as a limit does (zero, HOME, RELEASE): the shutdown. Safe from any thread.
  void request_end() { end_requested_.store(true, std::memory_order_release); }
  // Whether the run is over (read from any thread).
  bool ended() const { return ended_flag_.load(std::memory_order_acquire); }
  // Whether it holds control now (any thread).
  bool holding() const { return holding_flag_.load(std::memory_order_acquire); }

  const Explorer& explorer() const { return explorer_; }  // after the map thread has ended
  std::uint64_t out_dropped() const { return out_.dropped(); }

  // One pass: the inputs go to the Explorer and it is ticked on `grid`. True when it did something.
  bool step(std::int64_t now, const TileGrid& grid) {
    bool any = false;
    while (BusMsg* m = bus_.front()) {
      any = true;
      switch (m->kind) {
        case kEvState: {
          BusState s;
          explore_wire::StateStatusIn st;
          if (decode_state(m->data, m->len, &s) && explore_wire::decode_state_status(m->data, m->len, &st)) {
            explorer_.on_state(m->t_ns, s, st);
          }
          break;
        }
        case kEvControl: {
          explore_wire::ControlStateIn cs;
          if (explore_wire::decode_control_state(m->data, m->len, &cs)) explorer_.on_control_state(m->t_ns, cs);
          break;
        }
        case kEvBusEvent: {
          explore_wire::EventIn e;
          if (explore_wire::decode_event(m->data, m->len, &e)) explorer_.on_event(m->t_ns, e);
          break;
        }
        default: break;
      }
      bus_.pop();
    }
    if (frame_dirty_) {  // the map's frame changed (a correction): later poses are in the new one
      frame_dirty_ = false;
      explorer_.on_frame_change(now);
    }
    while (ExplorePoseMsg* p = pose_.front()) {
      any = true;
      ExplorePose ep = p->pose;  // the filter's own frame; the explorer plans on the map's
      if (frame_.on) frame_.apply(&ep.x, &ep.y, &ep.heading, nullptr);
      explorer_.on_pose(p->rx_ns, ep);
      pose_.pop();
    }
    if (end_requested_.load(std::memory_order_acquire)) explorer_.request_end(now, "roverslam is shutting down");
    explorer_.tick(now, grid);
    holding_flag_.store(explorer_.holding(), std::memory_order_release);
    if (explorer_.ended()) ended_flag_.store(true, std::memory_order_release);
    write_trace(now);
    return any;
  }

 private:
  // ---- the Explorer's wishes, encoded for the bus thread ----
  explore_wire::Stamp stamp(std::uint64_t* seq) {
    explore_wire::Stamp s;
    s.source_time_ns = static_cast<std::uint64_t>(wall_ns());
    s.synced = synced_.load(std::memory_order_relaxed);
    s.seq = ++*seq;
    return s;
  }
  void push(ExploreOutKind kind, std::size_t n) {
    // (encoded into scratch_; a message that did not fit is not sent)
    if (n == 0) return;
    ExploreOut* o = out_.claim();
    if (o == nullptr) return;
    o->kind = kind;
    o->len = static_cast<std::uint16_t>(n);
    std::memcpy(o->data, scratch_, n);
    out_.publish();
  }
  void take() override {
    push(kOutTake, explore_wire::encode_control_request(id_, explore_wire::kActionTake, label_, stamp(&seq_req_), scratch_, sizeof scratch_));
  }
  void release() override {
    push(kOutRelease, explore_wire::encode_control_request(id_, explore_wire::kActionRelease, label_, stamp(&seq_req_), scratch_, sizeof scratch_));
  }
  void home() override { push(kOutHome, explore_wire::encode_home(id_, stamp(&seq_home_), scratch_, sizeof scratch_)); }
  void intent(double linear, double angular, double pan_deg) override {
    push(kOutIntent, explore_wire::encode_intent(id_, static_cast<float>(linear), static_cast<float>(angular),
                                                 static_cast<float>(pan_deg), stamp(&seq_intent_), scratch_, sizeof scratch_));
  }
  void log(const char* line) override { std::fprintf(stderr, "roverslam: %s\n", line); }
  void stuck_mark(double x, double y, double heading, bool /*pivot*/) override {
    if (stuck_mark_ != nullptr) stuck_mark_(stuck_ctx_, x, y, heading);
  }

  void write_trace(std::int64_t now) {
    if (trace_ == nullptr || !explorer_.active()) return;
    if (last_trace_ != 0 && now - last_trace_ < 100000000) return;
    last_trace_ = now;
    const ExplorePose& p = explorer_.last_pose();
    const ExploreStats& st = explorer_.stats();
    std::fprintf(trace_, "%.3f,%s,%.4f,%.4f,%.4f,%.3f,%.3f,%u,%.0f,%.1f,%.3f,%.3f,%llu,%llu,%llu,%d\n", static_cast<double>(now) / 1e9,
                 Explorer::phase_name(explorer_.phase()), p.x, p.y, p.heading, p.v, p.w, static_cast<unsigned>(p.flags),
                 explorer_.range_cm(), explorer_.cmd_pan(), explorer_.cmd_linear(), explorer_.cmd_angular(),
                 static_cast<unsigned long long>(st.legs), static_cast<unsigned long long>(st.stations),
                 static_cast<unsigned long long>(st.stucks), explorer_.holding() ? 1 : 0);
    std::fflush(trace_);
  }

  Explorer explorer_;
  void (*stuck_mark_)(void*, double, double, double) = nullptr;
  void* stuck_ctx_ = nullptr;
  FrameOrigin frame_;
  bool frame_dirty_ = false;
  SpscRing<BusMsg> bus_;
  SpscRing<ExplorePoseMsg> pose_;
  SpscRing<ExploreOut> out_;
  char id_[explore_wire::kMaxControllerId + 1] = {0}, label_[explore_wire::kMaxLabel + 1] = {0};
  unsigned char scratch_[explore_wire::kMaxOutBytes] = {};
  std::uint64_t seq_req_ = 0, seq_home_ = 0, seq_intent_ = 0;
  std::atomic<bool> synced_{false}, end_requested_{false}, ended_flag_{false}, holding_flag_{false};
  std::FILE* trace_ = nullptr;
  std::int64_t last_trace_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_EXPLORE_SERVICE_HPP
