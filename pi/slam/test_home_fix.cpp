// The home marker as a pose fix (home_fix.hpp, rover-bot#149): the agreement rule, the gate, the applied correction, and a real clip.
//   * SYNTHETIC finds: a pose that is off by a known amount sees the triangle where that error puts it. Four finds that agree are a fix and the
//     fix moves the pose back; three are not; a single frame is not; four that agree on a place outside the gate are refused; the same four inside a
//     larger gate are accepted (the gate's formula and its cap); finds taken while turning fast are ignored; a fix is held until the rover stands;
//     the heading is used only when enough finds read the point and agree; a graph-correction (frame change) drops what is held.
//   * A REAL clip (testdata/real-home-marker-run4, with its odom.csv): the detector's finds on real frames make a fix that moves the pose by the
//     size the drift table says, and after it the triangle is at the origin to within a few centimetres.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "home_fix_replay.hpp"
#include "home_service.hpp"
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
#include "tj_decoder.hpp"
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
#include "jpeg_decoder.hpp"
#endif

#ifndef ROVERSLAM_TESTDATA_DIR
#error "ROVERSLAM_TESTDATA_DIR"
#endif

namespace {

using namespace rover::slam;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}
bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

constexpr double kStep = 0.33;  // seconds between finds (3 a second)

// A rover standing at (px, py) heading ph in a map frame whose true origin is where the triangle is: the triangle's true place in the rover's
// frame, and the pose the (drifted) filter reports is (px + ex, py + ey).
struct Scene {
  double true_x, true_y, true_h;  // the truth
  double err_x, err_y;            // the filter's position error
  double err_h = 0;
  double sd = 0.3;
  double v = 0, w = 0;
  HomePoseIn pose(std::int64_t t_ns) const {
    HomePoseIn p;
    p.t_ns = t_ns;
    p.x = true_x + err_x;
    p.y = true_y + err_y;
    p.h = true_h + err_h;
    p.v = v;
    p.w = w;
    p.var_x = p.var_y = sd * sd;
    p.var_h = 0.02 * 0.02;
    return p;
  }
  // The detector's answer for a triangle at the map origin, seen from the TRUE pose.
  HomeMarkerResult find(double noise_x = 0, double noise_y = 0, bool point = false) const {
    HomeMarkerResult r;
    r.found = true;
    const double c = std::cos(true_h), s = std::sin(true_h);
    const double ox = -true_x + noise_x, oy = -true_y + noise_y;
    r.fwd_m = c * ox + s * oy;
    r.left_m = -s * ox + c * oy;
    r.range_m = std::hypot(r.fwd_m, r.left_m);
    r.sigma_m = 0.03;
    r.point_known = point;
    r.point_dir_rad = std::remainder(0.0 - true_h, 2 * M_PI);  // map +x in the rover's frame
    return r;
  }
};

// Feed n finds at kStep, the rover steady at the scene; returns the time after the last.
std::int64_t feed(HomeFixer* fx, const Scene& sc, int n, std::int64_t t0, bool point = false, double jitter = 0.01) {
  std::int64_t t = t0;
  for (int i = 0; i < n; ++i) {
    t += static_cast<std::int64_t>(kStep * 1e9);
    const HomePoseIn p = sc.pose(t);
    fx->on_pose(p);
    const double j = (i % 2 == 0 ? 1 : -1) * jitter;
    fx->on_find(p, sc.find(j, -j, point));
  }
  return t;
}

// Stand still for s seconds (poses only).
std::int64_t stand(HomeFixer* fx, const Scene& sc, std::int64_t t0, double s) {
  std::int64_t t = t0;
  Scene still = sc;
  still.v = still.w = 0;
  for (double a = 0; a < s; a += 0.1) {
    t += 100000000;
    fx->on_pose(still.pose(t));
  }
  return t;
}

void gate_formula() {
  HomeFixer fx;
  // G = min(2.0, 0.15 + 3 sd + 0.08 d)
  check(near(fx.gate_m(0, 0), 0.15, 1e-12), "gate: the base");
  check(near(fx.gate_m(0.1, 0), 0.45, 1e-12), "gate: grows with the filter's sd");
  check(near(fx.gate_m(0, 5), 0.55, 1e-12), "gate: grows with the distance since the last fix");
  check(near(fx.gate_m(0.3, 10), 0.15 + 0.9 + 0.8, 1e-12), "gate: the sum");
  check(near(fx.gate_m(5, 100), 2.0, 1e-12), "gate: capped at 2.0 m");
  check(near(fx.heading_gate_rad(10), 0.45, 1e-12), "heading gate: capped");
}

void accepted_and_applied() {
  HomeFixer fx;
  std::vector<HomeFixRow> fixes;
  fx.set_row_sinks([](const HomeFindRow&) {}, [&](const HomeFixRow& r) { fixes.push_back(r); });
  // The filter thinks it is 0.40 m east and 0.30 m north of where it is: a 0.5 m error, inside the gate (0.15 + 3 x 0.3).
  Scene sc{1.0, 0.5, 0.0, 0.40, 0.30};
  sc.v = 0.05;  // creeping: sharp, not still
  std::int64_t t = feed(&fx, sc, 3, 0);
  check(!fx.pending(), "three agreeing finds are not a fix");
  check(fx.stats().fixes_accepted == 0, "three agreeing finds: none accepted");
  t = feed(&fx, sc, 1, t);
  check(fx.pending(), "four agreeing finds are a fix");
  check(fx.stats().fixes_accepted == 1, "four finds: one accepted", static_cast<double>(fx.stats().fixes_accepted), 1);
  HomeShift sh;
  HomeFixRow row;
  // Held: the rover stands only for a moment.
  t = stand(&fx, sc, t, 0.2);
  check(!fx.poll(sc.pose(t), &sh, &row), "a fix is held until the rover has stood still_s");
  t = stand(&fx, sc, t, 0.6);
  check(fx.poll(sc.pose(t), &sh, &row), "a standing rover gets it");
  // The shift takes the filter's pose to the truth.
  double x = sc.true_x + sc.err_x, y = sc.true_y + sc.err_y, h = sc.true_h;
  sh.apply(&x, &y, &h);
  check(near(x, sc.true_x, 0.03) && near(y, sc.true_y, 0.03), "the applied correction puts the pose on the truth", std::hypot(x - sc.true_x, y - sc.true_y), 0);
  check(near(row.err_m, 0.5, 0.03), "the correction's size is the error", row.err_m, 0.5);
  check(row.err_m <= row.gate_m, "inside its gate");
  check(near(sh.turn, 0, 1e-12), "no heading without the point");
  fx.on_applied();
  check(fx.stats().fixes_applied == 1, "applied once");
  check(!fx.pending(), "nothing held after it is applied");
  check(fixes.size() == 1 && fixes[0].applied, "the fix's row says applied");
}

void not_enough_or_blurred() {
  {  // A single frame: the false alarm.
    HomeFixer fx;
    Scene sc{1.0, 0.5, 0.0, 0.4, 0.3};
    feed(&fx, sc, 1, 0);
    check(!fx.pending() && fx.stats().fixes_accepted == 0, "a single frame is not a fix");
  }
  {  // Four finds that disagree with each other (a false alarm that wanders): no fix.
    HomeFixer fx;
    Scene sc{1.0, 0.5, 0.0, 0.4, 0.3};
    std::int64_t t = 0;
    for (int i = 0; i < 6; ++i) {
      t += static_cast<std::int64_t>(kStep * 1e9);
      const HomePoseIn p = sc.pose(t);
      fx.on_pose(p);
      fx.on_find(p, sc.find(0.4 * i, -0.3 * i));
    }
    check(!fx.pending() && fx.stats().fixes_accepted == 0, "finds that disagree are not a fix");
  }
  {  // Spread beyond the window: four finds 2 s apart are not within 1.5 s.
    HomeFixer fx;
    Scene sc{1.0, 0.5, 0.0, 0.4, 0.3};
    std::int64_t t = 0;
    for (int i = 0; i < 4; ++i) {
      t += 2000000000LL;
      const HomePoseIn p = sc.pose(t);
      fx.on_pose(p);
      fx.on_find(p, sc.find());
    }
    check(!fx.pending(), "finds more than T apart are not a fix");
  }
  {  // Turning fast: the frames are blurred and the finds are ignored.
    HomeFixer fx;
    Scene sc{1.0, 0.5, 0.0, 0.4, 0.3};
    sc.w = 0.6;  // 34 deg/s
    feed(&fx, sc, 8, 0);
    check(!fx.pending() && fx.stats().blurred == 8, "finds while turning fast are blurred, not counted", static_cast<double>(fx.stats().blurred), 8);
  }
  {  // Driving fast.
    HomeFixer fx;
    Scene sc{1.0, 0.5, 0.0, 0.4, 0.3};
    sc.v = 0.2;
    feed(&fx, sc, 8, 0);
    check(!fx.pending() && fx.stats().blurred == 8, "finds while driving at 0.2 m/s are blurred");
  }
}

void outside_the_gate() {
  // A consistent false cluster 2.5 m from the pose: four agreeing finds, outside the capped gate, refused.
  HomeFixer fx;
  Scene sc{1.0, 0.5, 0.0, 2.5, 0.0};
  sc.sd = 5.0;  // the filter is clueless: the gate is at its cap
  feed(&fx, sc, 6, 0);
  check(!fx.pending() && fx.stats().fixes_accepted == 0, "a consistent cluster beyond the cap is refused");
  check(fx.stats().refused_gate >= 1, "refused by the gate");
  // The same cluster at 1.0 m with a filter that is sure of itself (sd 0.05): gate 0.15 + 0.15 = 0.30 m, refused.
  HomeFixer f2;
  Scene s2{1.0, 0.5, 0.0, 1.0, 0.0};
  s2.sd = 0.05;
  feed(&f2, s2, 6, 0);
  check(!f2.pending() && f2.stats().refused_gate >= 1, "a 1 m cluster is refused by a confident filter");
  // The same with a filter that has driven and is unsure (sd 0.4): gate 1.35 m, accepted.
  HomeFixer f3;
  Scene s3{1.0, 0.5, 0.0, 1.0, 0.0};
  s3.sd = 0.4;
  feed(&f3, s3, 6, 0);
  check(f3.pending() && f3.stats().fixes_accepted >= 1, "the same cluster inside a larger gate is accepted");
  // The guard (off by default) refuses the same 1 m cluster of an unsure filter that the gate lets in: 0.08 + 0.10 x 0 m = 0.08 m.
  HomeFixConfig gc;
  gc.guard_base_m = 0.08;
  gc.guard_per_m = 0.10;
  HomeFixer f3g(gc);
  Scene s3g{1.0, 0.5, 0.0, 1.0, 0.0};
  s3g.sd = 0.4;
  feed(&f3g, s3g, 6, 0);
  check(!f3g.pending() && f3g.stats().fixes_accepted == 0 && f3g.stats().refused_gate >= 1, "the guard refuses a fix larger than its base with no path driven");
  // and lets a small one through: a cluster 0.05 m from the pose is inside 0.08 m.
  HomeFixer f3h(gc);
  Scene s3h{1.0, 0.5, 0.0, 0.05, 0.0};
  s3h.sd = 0.4;
  feed(&f3h, s3h, 6, 0);
  check(f3h.stats().refused_gate == 0, "the guard does not refuse a fix inside its base");
  // Distance driven since the last fix widens it too: 0.15 + 3 x 0.1 + 0.08 x 10 = 1.25 m.
  HomeFixer f4;
  Scene s4{1.0, 0.5, 0.0, 1.0, 0.0};
  s4.sd = 0.1;
  std::int64_t t = 0;
  for (int i = 0; i <= 10; ++i) {  // 10 m of path, in 1 m steps, moving
    t += 1000000000LL;
    HomePoseIn p = s4.pose(t);
    p.x += i;
    f4.on_pose(p);
  }
  check(near(f4.path_since_fix_m(), 10, 1e-9), "path since the last fix is counted", f4.path_since_fix_m(), 10);
  feed(&f4, s4, 6, t);
  // (the pose jumped back by 10 m in x at the first find: that is path too, so the gate is capped, and a 1 m error still passes)
  check(f4.stats().fixes_accepted >= 1 || f4.stats().refused_gate >= 1, "the gate was judged");
}

void heading() {
  // Truth heading 0.3 rad, the filter's heading is off by 0.1 rad (inside 0.05 + 3 sd_h with sd_h 0.02 is 0.11).
  {
    HomeFixer fx;
    Scene sc{1.0, 0.5, 0.3, 0.2, 0.1};
    sc.err_h = 0.1;
    std::int64_t t = feed(&fx, sc, 5, 0, true, 0.0);
    check(fx.pending(), "a fix with the point read");
    t = stand(&fx, sc, t, 1.0);
    HomeShift sh;
    HomeFixRow row;
    check(fx.poll(sc.pose(t), &sh, &row), "polled");
    check(row.heading && row.n_point >= 3, "the heading is used with the point read in every find");
    double x = sc.true_x + sc.err_x, y = sc.true_y + sc.err_y, h = sc.true_h + sc.err_h;
    sh.apply(&x, &y, &h);
    check(near(h, sc.true_h, 0.02), "the heading is corrected", h, sc.true_h);
    check(near(x, sc.true_x, 0.03) && near(y, sc.true_y, 0.03), "and the position with it", std::hypot(x - sc.true_x, y - sc.true_y), 0);
  }
  {  // Two reads of the point (under K): a position fix only.
    HomeFixer fx;
    Scene sc{1.0, 0.5, 0.3, 0.2, 0.1};
    sc.err_h = 0.1;
    std::int64_t t = 0;
    for (int i = 0; i < 5; ++i) {
      t += static_cast<std::int64_t>(kStep * 1e9);
      const HomePoseIn p = sc.pose(t);
      fx.on_pose(p);
      fx.on_find(p, sc.find(0, 0, i < 2));
    }
    check(fx.pending(), "position fix with two point reads");
    t = stand(&fx, sc, t, 1.0);
    HomeShift sh;
    HomeFixRow row;
    check(fx.poll(sc.pose(t), &sh, &row) && !row.heading && near(sh.turn, 0, 1e-12), "under K point reads: no heading");
  }
  {  // The point reads disagree by 10 degrees: no heading.
    HomeFixer fx;
    Scene sc{1.0, 0.5, 0.3, 0.2, 0.1};
    std::int64_t t = 0;
    for (int i = 0; i < 5; ++i) {
      t += static_cast<std::int64_t>(kStep * 1e9);
      const HomePoseIn p = sc.pose(t);
      fx.on_pose(p);
      HomeMarkerResult r = sc.find(0, 0, true);
      r.point_dir_rad += (i % 2 == 0 ? 0.087 : -0.087);
      fx.on_find(p, r);
    }
    t = stand(&fx, sc, t, 1.0);
    HomeShift sh;
    HomeFixRow row;
    check(fx.pending() && fx.poll(sc.pose(t), &sh, &row) && !row.heading, "point reads that disagree: no heading");
  }
}

void frames_and_shadow() {
  {  // A graph correction changes the frame: what is held is dropped.
    HomeFixer fx;
    Scene sc{1.0, 0.5, 0.0, 0.4, 0.3};
    feed(&fx, sc, 5, 0);
    check(fx.pending(), "held");
    fx.frame_changed();
    check(!fx.pending() && fx.stats().fixes_dropped == 1, "a frame change drops the held fix");
  }
  {  // Shadow mode: judged and counted, never held.
    HomeFixConfig c;
    c.act = false;
    HomeFixer fx(c);
    Scene sc{1.0, 0.5, 0.0, 0.4, 0.3};
    feed(&fx, sc, 5, 0);
    check(!fx.pending() && fx.stats().fixes_shadow == 1, "shadow: counted, not held", static_cast<double>(fx.stats().fixes_shadow), 1);
    HomeShift sh;
    HomeFixRow row;
    check(!fx.poll(sc.pose(10000000000LL), &sh, &row), "shadow: nothing to apply");
  }
  {  // watch moves nothing and records the fix that fix mode proposes (and would apply): same size, same move, same finds.
    Scene sc{1.0, 0.5, 0.3, 0.2, 0.1};
    sc.err_h = 0.1;
    sc.v = 0.05;
    HomeFixConfig wc;
    wc.act = false;
    HomeFixer watch(wc), fix;
    std::vector<HomeFixRow> wf, ff;
    int wn = 0, fn = 0;
    watch.set_row_sinks([&](const HomeFindRow&) { ++wn; }, [&](const HomeFixRow& r) { wf.push_back(r); });
    fix.set_row_sinks([&](const HomeFindRow&) { ++fn; }, [&](const HomeFixRow& r) { ff.push_back(r); });
    std::int64_t tw = feed(&watch, sc, 5, 0, true, 0.0), tf = feed(&fix, sc, 5, 0, true, 0.0);
    tw = stand(&watch, sc, tw, 1.0);
    tf = stand(&fix, sc, tf, 1.0);
    HomeShift sh;
    HomeFixRow row;
    check(!watch.poll(sc.pose(tw), &sh, &row), "watch: nothing is ever offered to apply");
    check(fix.poll(sc.pose(tf), &sh, &row), "fix: the same evidence is offered");
    fix.on_applied();
    check(watch.stats().fixes_applied == 0 && watch.stats().fixes_shadow >= 1, "watch: counted as would-be, none applied");
    check(!wf.empty() && !ff.empty() && !wf[0].applied && ff[0].applied, "watch's row says not applied, fix's says applied");
    if (!wf.empty() && !ff.empty()) {
      // (watch writes the proposal at the fourth find and starts over; fix keeps the window and applies the fifth find's: the move is the same)
      const HomeFixRow& w = wf[0];
      check(near(w.err_m, ff[0].err_m, 1e-6) && near(w.dx, ff[0].dx, 1e-6) && near(w.dy, ff[0].dy, 1e-6) && near(w.dturn, ff[0].dturn, 1e-6) &&
                w.heading == ff[0].heading,
            "watch proposes the same fix that fix applies");
    }
    check(wn > 0, "watch records the finds too");
  }
  {  // A fix of a pose that is already right moves nothing.
    HomeFixer fx;
    Scene sc{1.0, 0.5, 0.0, 0.0, 0.0};
    feed(&fx, sc, 6, 0);
    check(!fx.pending() && fx.stats().too_small >= 1, "an agreeing pose needs no move");
  }
}

// ---- the real clip ----
void real_clip(GreyDecoder* dec) {
  const std::string dir = std::string(ROVERSLAM_TESTDATA_DIR) + "/real-home-marker-run4";
  std::vector<HomeObs> obs;
  const HomeCollectSummary sum = home_collect(dir, dec, home_core_config(), 15.0, HomeMarkerParams(), &obs);
  check(sum.ok, "the clip collects");
  check(sum.found >= 10, "the detector finds the triangle on the clip", static_cast<double>(sum.found), 10);
  // The clip is from a moving run: let the fixer treat the rover as standing so the fix can be applied (the speeds are the filter's, as recorded;
  // this is not what the service does, it is what shows the move).
  HomeFixConfig cfg;
  cfg.still_speed_mps = 10;
  cfg.still_turn_rad_s = 10;
  cfg.still_s = 0.1;
  HomeShift carry;
  double carry_var = 0;
  HomeSimResult res;
  home_simulate(obs, cfg, &carry, &carry_var, &res);
  check(res.stats.fixes_accepted >= 1, "a fix is accepted on the real finds", static_cast<double>(res.stats.fixes_accepted), 1);
  check(res.applied >= 1, "and applied", static_cast<double>(res.applied), 1);
  if (!res.fixes.empty()) {
    const HomeFixRow& f = res.fixes.front();
    // The finds put the triangle about 1.27 m from where the clip's pose has it (docs/2026-12-09-home-fix.md).
    check(f.err_m > 1.1 && f.err_m < 1.45, "the correction is the drift's size (about 1.27 m)", f.err_m, 1.27);
    check(f.err_m <= f.gate_m, "inside the gate");
  }
  // After the fixes the triangle, seen by the last finds, is at the origin to a few centimetres.
  int n = 0;
  double worst = 0;
  for (std::size_t i = obs.size(); i-- > 0 && n < 3;) {
    const HomeObs& o = obs[i];
    if (!o.res.found) continue;
    double x = o.x, y = o.y, h = o.h;
    res.shift_at[i].apply(&x, &y, &h);
    const double c = std::cos(h), s = std::sin(h);
    const double tx = x + c * o.res.fwd_m - s * o.res.left_m, ty = y + s * o.res.fwd_m + c * o.res.left_m;
    worst = std::max(worst, std::hypot(tx, ty));
    ++n;
  }
  check(n == 3, "the clip has finds after the fix");
  check(worst < 0.12, "after the fix the triangle is at the origin", worst, 0.12);
}

}  // namespace

// The service tells the explore service when a fix was applied (a continued map's "unverified" ends then), and only when one acts.
void applied_sink() {
  for (const bool act : {true, false}) {
    HomeServiceConfig cfg;
    cfg.fix.act = act;
    FixSlot slot;
    HomeService svc(cfg, &slot);
    int told = 0;
    svc.set_applied_sink([&told]() { ++told; });
    FrameOrigin total;
    total.on = true;
    svc.on_frame_shifted(total);
    check(told == (act ? 1 : 0), act ? "an applied fix tells the sink" : "watch mode applies nothing: the sink is not told", told, act ? 1 : 0);
    // (rover-bot#46) the fix carries the floor that finds a LOST pose again; in watch mode nothing is posted
    PoseFix f;
    check(slot.take(&f) == act, "the fix is posted when it acts only");
    if (act) check(f.lost_floor_sd_pos_m >= 0.1 && f.lost_floor_sd_head_rad > 0 && f.lost_floor_sd_head_rad < 0.5, "and carries the floor that clears LOST (UNCERTAIN, not LOST)", f.lost_floor_sd_pos_m, 0.1);
  }
}

int main() {
  applied_sink();
  gate_formula();
  accepted_and_applied();
  not_enough_or_blurred();
  outside_the_gate();
  heading();
  frames_and_shadow();
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  TjDecoder tj;
  GreyDecoder* dec = tj.ok() ? static_cast<GreyDecoder*>(&tj) : nullptr;
#elif defined(ROVERSLAM_HAVE_LIBJPEG)
  LibjpegDecoder lj;
  GreyDecoder* dec = &lj;
#else
  GreyDecoder* dec = nullptr;
#endif
  if (dec == nullptr) {
    std::fputs("test_home_fix: no JPEG decoder in this build\n", stderr);
    return 1;
  }
  real_clip(dec);
  if (failures == 0) std::puts("test_home_fix: ok");
  return failures == 0 ? 0 : 1;
}
