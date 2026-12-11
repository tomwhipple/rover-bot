// Host test of how MapWorker (map_service.hpp) routes the home marker's shift of the map frame (rover-bot#45): to a station handler that takes it as an anchor
// of its pose graph (on_home_anchor true: the worker moves nothing, counts an anchor, and still tells the observer the frame moved), or to the worker's own
// apply_shift (the handler declines, or there is none: as on main). The observer is a stand-in that asks for one shift at its first valid pose.
#include <cmath>
#include <cstdio>

#include "map_service.hpp"

namespace {

using namespace rover::slam;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}

struct Asker : MapObserver {
  bool asked = false;
  int shifted = 0;
  FrameOrigin last_total;
  bool on_pose(const PoseIn& p, FrameOrigin* shift) override {
    (void)p;
    if (asked) return false;
    asked = true;
    shift->on = true;
    shift->x = 0.30;
    shift->y = -0.10;
    shift->heading = 0.05;
    return true;
  }
  void on_frame_shifted(const FrameOrigin& total) override {
    ++shifted;
    last_total = total;
  }
  ShiftDetail shift_detail() const override {
    ShiftDetail d;
    d.sigma_m = 0.07;
    d.sigma_turn = 0.03;
    d.heading = true;
    return d;
  }
};

struct Handler : StationHandler {
  bool take = false;
  int anchors = 0;
  FrameOrigin got;
  double sd = 0;
  bool heading = false;
  void on_station(const Station&, Mapper&, const PoseIn&, bool) override {}
  void on_finish(const Mapper&, const PoseIn&, bool) override {}
  bool on_home_anchor(const FrameOrigin& shift, const MapObserver::ShiftDetail& d, std::int64_t) override {
    ++anchors;
    got = shift;
    sd = d.sigma_m;
    heading = d.heading;
    return take;
  }
};

void push_poses(MapWorker* w, int n) {
  for (int k = 0; k < n; ++k) {
    MapEvent* e = w->events().claim();
    e->t_ns = 1000000000LL + k * 66000000LL;
    e->is_pose = true;
    e->pose = PoseIn();
    e->pose.t_ns = e->t_ns;
    e->pose.valid = true;
    e->pose.var_x = e->pose.var_y = e->pose.var_h = 1e-8;
    w->events().publish();
  }
}

}  // namespace

int main() {
  MapConfig cfg;
  StationConfig sc;
  {  // the handler takes the sighting: the graph will move the frame
    MapWorker w(cfg, 256, 1000000000);
    Asker obs;
    Handler h;
    h.take = true;
    w.set_observer(&obs);
    w.enable_stations(sc, 0, false, 0, 0, 0, &h);
    push_poses(&w, 5);
    w.step(2000000000LL, false);
    check(h.anchors == 1, "the handler is offered the sighting once", h.anchors, 1);
    check(std::fabs(h.got.x - 0.30) < 1e-12 && std::fabs(h.got.heading - 0.05) < 1e-12, "with the shift the observer asked for");
    check(std::fabs(h.sd - 0.07) < 1e-12 && h.heading, "and the sighting's own sigmas");
    check(w.anchors() == 1 && w.shifts() == 0, "taken as an anchor: the worker moved nothing", static_cast<double>(w.shifts()), 0);
    check(!w.frame_shift()->on, "the frame's shift stays off");
    check(obs.shifted == 1, "the observer is told the frame moved, once", obs.shifted, 1);
  }
  {  // the handler declines (a shadow corrector): the worker shifts the frame as it always did
    MapWorker w(cfg, 256, 1000000000);
    Asker obs;
    Handler h;
    h.take = false;
    w.set_observer(&obs);
    w.enable_stations(sc, 0, false, 0, 0, 0, &h);
    push_poses(&w, 5);
    w.step(2000000000LL, false);
    check(h.anchors == 1, "a declining handler is still offered it (a shadow corrector keeps the copy)", h.anchors, 1);
    check(w.shifts() == 1 && w.anchors() == 0, "declined: the worker shifts the frame", static_cast<double>(w.shifts()), 1);
    check(w.frame_shift()->on && std::fabs(w.frame_shift()->x - 0.30) < 1e-12, "by the observer's shift");
    check(obs.shifted == 1, "and the observer is told once", obs.shifted, 1);
  }
  {  // no station handler at all (the home fix with no corrector, or no map directory): as on main
    MapWorker w(cfg, 256, 1000000000);
    Asker obs;
    w.set_observer(&obs);
    push_poses(&w, 5);
    w.step(2000000000LL, false);
    check(w.shifts() == 1 && w.anchors() == 0 && w.frame_shift()->on, "no handler: the worker shifts the frame");
  }
  {  // a person's word that the rover is on the home marker (rover-bot#46): the pose now is the map's origin; the observer's own fix is not called
    MapWorker w(cfg, 256, 1000000000);
    Asker obs;
    obs.asked = true;  // (it asks for nothing)
    w.set_observer(&obs);
    std::string why;
    check(!w.declare_pose(true, &why) && !why.empty(), "no pose seen yet: the word is refused, with a reason");
    for (int k = 0; k < 5; ++k) {
      MapEvent* e = w.events().claim();
      e->t_ns = 1000000000LL + k * 66000000LL;
      e->is_pose = true;
      e->pose = PoseIn();
      e->pose.t_ns = e->t_ns;
      e->pose.valid = true;
      e->pose.x = 1.0;
      e->pose.y = 2.0;
      e->pose.heading = 0.5;
      e->pose.var_x = e->pose.var_y = e->pose.var_h = 1e-8;
      w.events().publish();
    }
    w.step(2000000000LL, false);
    double x = 0, y = 0, h = 0;
    check(w.last_map_pose(&x, &y, &h) && std::fabs(x - 1.0) < 1e-12 && std::fabs(h - 0.5) < 1e-12, "the worker has the pose it was given");
    check(w.declare_pose(false, &why) && !w.frame_shift()->on, "a word without 'home': the frame is not moved");
    check(w.declare_pose(true, &why) && w.frame_shift()->on && w.shifts() == 1, "on the marker: the frame is moved");
    check(w.last_map_pose(&x, &y, &h) && std::fabs(x) < 1e-9 && std::fabs(y) < 1e-9 && std::fabs(h) < 1e-9, "and the pose now is the origin (0, 0, 0)", x, 0);
    double fx = 1.0, fy = 2.0, fh = 0.5;  // the filter's pose through the frame the worker keeps for the explorer and the pose message
    w.total_frame().apply(&fx, &fy, &fh, nullptr);
    check(std::fabs(fx) < 1e-9 && std::fabs(fy) < 1e-9 && std::fabs(fh) < 1e-9, "the shared frame carries the filter's pose to the origin too", fx, 0);
    check(obs.shifted == 0, "the observer's on_frame_shifted (which would post a fix of its own) was not called", obs.shifted, 0);
    check(w.skipped_while_lost() == 0, "nothing was dropped as LOST in this run", static_cast<double>(w.skipped_while_lost()), 0);
  }
  if (failures == 0) std::puts("test_map_anchor: all passed");
  return failures == 0 ? 0 : 1;
}
