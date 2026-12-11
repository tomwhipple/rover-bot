// Host test of how MapWorker (map_service.hpp) feeds the driven path (trail_feed.hpp, rover-bot#163): every valid mapper pose in the map frame, with the
// by-hand flag of the moment; nothing while the pose is LOST or invalid; the line broken where the pose is corrected (the home marker's fix, a person's
// word about the pose, a station's correction) and the trail cleared when a map is loaded; the snapshot for the bus thread appears with step(.., true).
#include <cmath>
#include <cstdio>
#include <string>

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

// Asks for one small shift of the map frame (2 cm: under the trail's 0.25 m jump rule, so only the break explains a new segment) at its first valid pose.
struct SmallFix : MapObserver {
  bool asked = false;
  bool on_pose(const PoseIn&, FrameOrigin* shift) override {
    if (asked) return false;
    asked = true;
    shift->on = true;
    shift->x = 0.02;
    return true;
  }
  void on_frame_shifted(const FrameOrigin&) override {}
};

constexpr std::int64_t kT0 = 1000000000LL;

// One pose k * 0.1 m along x (0.1 m steps: all kept), valid unless told, with the flags given.
void push(MapWorker* w, int k, bool valid = true, std::uint32_t flags = 0) {
  MapEvent* e = w->events().claim();
  e->t_ns = kT0 + k * 66000000LL;
  e->is_pose = true;
  e->pose = PoseIn();
  e->pose.t_ns = e->t_ns;
  e->pose.valid = valid;
  e->pose.flags = flags;
  e->pose.x = 0.1 * k;
  e->pose.var_x = e->pose.var_y = e->pose.var_h = 1e-8;
  w->events().publish();
}

}  // namespace

int main() {
  MapConfig cfg;
  {  // poses are added; by hand when no run is on; LOST and invalid poses are not
    MapWorker w(cfg, 256, 1000000000);
    w.set_free_driving(false);
    for (int k = 0; k < 4; ++k) push(&w, k);
    w.step(2 * kT0, false);
    const Trail<kTrailCapacity>& t = w.trail()->trail();
    check(t.size() == 4, "four valid poses are four points", static_cast<double>(t.size()), 4);
    check((t[0].flags & kTrailSegmentStart) != 0 && (t[1].flags & kTrailSegmentStart) == 0, "the first starts a segment, the next does not");
    check((t[3].flags & kTrailByHand) == 0, "driven by a run: no by-hand flag");
    w.set_free_driving(true);
    for (int k = 4; k < 7; ++k) push(&w, k);
    push(&w, 7, true, kFlagLost);                   // LOST: nothing
    push(&w, 8, false, 0);                          // invalid: nothing
    push(&w, 9, true, kFlagUncertain | kFlagSlip);  // uncertain is not lost
    w.step(2 * kT0, false);
    check(t.size() == 8, "three more by hand and one uncertain pose; the LOST and the invalid are not added", static_cast<double>(t.size()), 8);
    check((t[4].flags & kTrailByHand) != 0 && (t[7].flags & kTrailByHand) != 0, "by-hand points say so");
    check(std::fabs(t[7].x_m - 0.9f) < 1e-5f, "the last is the pose at 0.9 m, not the LOST one at 0.7 m", t[7].x_m, 0.9);
    // the snapshot only comes with step(.., true), and holds what the trail holds
    TrailSnapshot s;
    std::uint64_t seq = 0;
    check(!w.trail()->take(&s, &seq), "no snapshot before a step that publishes");
    w.step(4 * kT0, true);
    check(w.trail()->take(&s, &seq) && s.n == 8 && s.x_mm[7] == 900, "after it: eight points, the last at 900 mm", s.n, 8);
  }
  {  // a home fix breaks the line: the pose after it starts a segment although the step is small
    MapWorker w(cfg, 256, 1000000000);
    SmallFix obs;
    w.set_observer(&obs);
    for (int k = 0; k < 5; ++k) push(&w, k);
    w.step(2 * kT0, false);
    const Trail<kTrailCapacity>& t = w.trail()->trail();
    check(w.shifts() == 1 && t.size() == 5, "one shift applied, five points", static_cast<double>(w.shifts()), 1);
    check((t[1].flags & kTrailSegmentStart) != 0, "the point after the fix starts a segment (the fix was asked for at the first pose)");
    check((t[2].flags & kTrailSegmentStart) == 0, "and the next does not");
  }
  {  // a person's word about the pose (CONFIRM_POSE): without moving the frame, with it
    MapWorker w(cfg, 256, 1000000000);
    SmallFix obs;
    obs.asked = true;
    w.set_observer(&obs);
    for (int k = 0; k < 3; ++k) push(&w, k);
    w.step(2 * kT0, false);
    std::string why;
    check(w.declare_pose(false, &why), "declared, frame not moved");
    push(&w, 3);
    w.step(2 * kT0, false);
    const Trail<kTrailCapacity>& t = w.trail()->trail();
    check(t.size() == 4 && (t[3].flags & kTrailSegmentStart) != 0, "the pose after a word without 'home' starts a segment", static_cast<double>(t.size()), 4);
    check(w.declare_pose(true, &why), "declared at home");
    push(&w, 4);
    w.step(2 * kT0, false);
    check(t.size() == 5 && (t[4].flags & kTrailSegmentStart) != 0, "and so does the one after a word at home", static_cast<double>(t.size()), 5);
  }
  {  // a map is loaded: the path so far is not its own
    MapWorker w(cfg, 256, 1000000000);
    w.trail()->add(1.0, 1.0, 0.0, kT0, false);
    w.trail()->add(1.1, 1.0, 0.0, kT0 + 1000000, false);
    check(w.trail()->trail().size() == 2, "two points before the load");
    const std::uint32_t rev = w.trail()->trail().revision();
    rover::TileGrid g(cfg.cell_m, cfg.max_tiles);
    check(w.load_map(g), "an empty saved grid loads");
    check(w.trail()->trail().size() == 0 && w.trail()->trail().revision() != rev, "the trail is empty after it, and says it changed");
  }
  if (failures != 0) {
    std::fprintf(stderr, "test_map_trail: %d checks failed\n", failures);
    return 1;
  }
  std::puts("test_map_trail: ok");
  return 0;
}
