// The camera as a range sensor (rover-bot#123, docs/2026-12-07-camera-range.md): the geometry of the floor boundary for the level and for
// the measured camera, the corridor's range, the exposure compensation and the declared start of the floor model, and what the floor follower
// says on clips of the real rover's taped drives (pi/slam/testdata/real-tape-leg3, -leg6, -leg7; the pins are what the study measured,
// loose where the tape is: the tape is read to an inch by eye).
//   * the nearest floor the picture shows is 0.55 to 0.60 m from the lens with the measured camera, 0.43 m with the level one: the blind strip;
//   * a foot at the same image row is 1.5 to 2 times as far for the measured camera as for the level one at 1 m (the 4.7 degrees of up-tilt);
//   * the corridor takes the nearest foot in a body's width and reports clear only when no foot is in it;
//   * the exposure gain finds the ratio at which the model holds the floor again, and leaves a frame the model holds, a wall of another hue
//     and a ratio out of range alone;
//   * with no sonar certificate the model starts from the declared patch and the follower answers on the real clips;
//   * on the real clips the level camera's foot is near the lens far short of the measured camera's, and the measured camera's foot at the end
//     of the 4 s leg is within a metre-wide window around the bin (a stand-in for the tape's inch).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include "camera_range.hpp"
#include "camera_stop.hpp"
#include "floor_feed.hpp"
#include "floor_layer.hpp"
#include "floor_probe.hpp"
#include "floor_replay.hpp"
#include "map_feed.hpp"
#include "map_service.hpp"
#include "replay.hpp"
#include "slam_config.hpp"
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
    std::fprintf(stderr, "FAIL: %s (got %.6g, want %.6g)\n", what, got, want);
    ++failures;
  }
}

constexpr int kW = 324, kH = 243;

CameraConfig real_camera(bool mounted) {
  rover_conf::Conf conf = rover::slam::defaults_old_mast();
  conf["slam_cam_mount"] = mounted ? "pan" : "level";
  return core_config_from(conf).camera;
}

void geometry() {
  FloorParams prm;
  FloorGeometry gm, gl;
  check(gm.set(CameraModel(real_camera(true), kW, kH), kW, kH, prm), "the measured camera's floor geometry");
  check(gl.set(CameraModel(real_camera(false), kW, kH), kW, kH, prm), "the level camera's floor geometry");
  const double near_m = gm.band_near(gm.bands / 2, 0), near_l = gl.band_near(gl.bands / 2, 0);
  check(near_m > 0.54 && near_m < 0.60, "the nearest floor the measured camera shows is 0.54 to 0.60 m from the lens (the blind strip)", near_m, 0.565);
  check(near_l > 0.42 && near_l < 0.44, "the level camera's is 0.43 m", near_l, 0.43);
  // The same cell row, two distances: at about 1 m (the level model's) the measured camera's is 1.5 to 2.2 times as far.
  int row = -1;
  for (int r = 0; r < gl.rows; ++r)
    if (gl.d_near[r] >= 0.95) {
      row = r;
      break;
    }
  check(row > 0, "the level geometry has a cell row at 1 m");
  if (row > 0) {
    const double ratio = gm.band_near(gm.bands / 2, row) / gl.d_near[row];
    check(ratio > 1.5 && ratio < 2.2, "a foot at the level model's 1 m is 1.5 to 2.2 times as far for the measured camera", ratio, 1.8);
  }
  // The independent formula at the middle column: the floor at a pixel row v below the centre is h / tan(atan(v / f) - up) ahead.
  const CameraModel mc(real_camera(true), kW, kH);
  const double up = 4.7 * kPi / 180.0;
  const double v = 40.0, f = mc.focal();
  double x = 0, y = 0;
  check(mc.pixel_to_floor(mc.cx(), mc.cy() + v, &x, &y, 1e6), "a pixel under the horizon reaches the floor");
  const double want = 0.165 / std::tan(std::atan(v / f) - up);
  check(std::fabs(x - want) < 0.05 * want, "the measured camera's floor distance agrees with h / tan(atan(v / f) - 4.7 degrees) within 5 %", x, want);
}

void corridor() {
  BandPoint p[kFloorBands];
  for (int b = 0; b < kFloorBands; ++b) p[b] = BandPoint();
  // Three bands: a foot at 1.2 m straight ahead, a foot at 0.9 m 0.4 m to the left (outside the body's corridor), a clear band at 2.0 m ahead.
  p[0].kind = kFloorFoot, p[0].x = 1.2f, p[0].y = 0.02f;
  p[1].kind = kFloorFoot, p[1].x = 0.9f, p[1].y = 0.4f;
  p[2].kind = kFloorClear, p[2].x = 2.0f, p[2].y = -0.03f;
  CorridorRange r = corridor_range(p, 3, 0.0, 0.0, 0.16);
  check(r.foot && std::fabs(r.range_m - 1.2) < 1e-6 && r.bands_foot == 1 && r.bands_clear == 1, "the corridor's nearest foot is the one in the body's width", r.range_m, 1.2);
  r = corridor_range(p, 3, 0.0, 0.1, 0.16);
  check(std::fabs(r.range_m - 1.1) < 1e-6, "the range is from the body's front", r.range_m, 1.1);
  // The head turned 0.3 rad to the left: the 0.4 m left foot is now ahead of the heading's line.
  r = corridor_range(p, 3, 0.3, 0.0, 0.16);
  check(!r.foot || r.range_m > 1.0, "a turned head puts other bands in the corridor", r.range_m, 0);
  p[0].kind = kFloorUnknown;
  r = corridor_range(p, 3, 0.0, 0.0, 0.16);
  check(!r.foot && r.bands_clear == 1 && std::fabs(r.range_m - 2.0) < 1e-6 && std::fabs(r.clear_to_m - 2.0) < 1e-6, "no foot: the corridor is clear to the shortest clear band", r.range_m, 2.0);
  p[2].kind = kFloorUnknown;
  r = corridor_range(p, 3, 0.0, 0.0, 0.16);
  check(!r.foot && r.bands_clear == 0 && r.bands_foot == 0, "nothing in the corridor: no answer");
}

// A synthetic near patch: every cell of rows 0 .. patch_rows at (y, cu, cv, t).
void fill(FloorFeatures* f, int rows, int bands, int y, int cu, int cv, int t) {
  f->rows = rows;
  f->bands = bands;
  for (int r = 0; r < rows; ++r)
    for (int b = 0; b < bands; ++b) {
      f->y[r][b] = static_cast<std::int16_t>(y);
      f->cu[r][b] = static_cast<std::int16_t>(cu);
      f->cv[r][b] = static_cast<std::int16_t>(cv);
      f->t[r][b] = static_cast<std::int16_t>(t);
    }
}

void exposure() {
  FloorParams prm;
  prm.expose_pct = 45;
  auto f = std::make_unique<FloorFeatures>();
  FloorModel m;
  fill(f.get(), 40, 40, 800, 10, 20, 30);
  check(m.learn(*f, prm, nullptr, 0, prm.patch_rows, true) > 0, "the model learns the carpet at brightness 800");
  check(floor_exposure_gain(*f, m, prm) == 256, "a frame the model holds is left alone");
  fill(f.get(), 40, 40, 1000, 10, 20, 36);  // the same carpet 25 % brighter
  const int g = floor_exposure_gain(*f, m, prm);
  check(g >= 310 && g <= 330, "the carpet 25 % brighter: the gain is about 1.25", g, 320);
  floor_apply_gain(f.get(), g);
  check(floor_in_proto(prm, m.proto(0), f->y[0][0], f->cu[0][0], f->cv[0][0], f->t[0][0]), "after the gain the carpet is in the model");
  fill(f.get(), 40, 40, 1000, 90, -40, 30);  // a wall of another hue
  check(floor_exposure_gain(*f, m, prm) == 256, "another hue is not compensated into floor");
  fill(f.get(), 40, 40, 1900, 10, 20, 30);  // far too bright: out of range
  check(floor_exposure_gain(*f, m, prm) == 256, "a ratio past expose_pct is left alone");
  prm.expose_pct = 0;
  fill(f.get(), 40, 40, 1000, 10, 20, 36);
  check(floor_exposure_gain(*f, m, prm) == 256, "off by default");
}

// What the camera layer says on a clip: the nearest foot in the corridor, for both geometries, per frame it followed.
struct FrameRange {
  bool used = false;
  double lens_ms = 0;
  CorridorRange m, l;
  int feet_at_bottom = 0;
  CameraRangeIn cr;  // what the mapper handed the explorer for this frame (the status string is a literal: it stays valid)
};

class Collect : public FloorObserver {
 public:
  explicit Collect(const CameraConfig& level, const Mapper* mapper = nullptr) : mapper_(mapper), level_cfg_(level) {
    level_cfg_.mounted = false;
    level_cfg_.tilt_deg = 0;
  }
  void on_floor_context(std::int64_t, const FloorContext& c) override { ctx_ = c; }
  void on_floor_frame(std::int64_t t_ns, const char* status, const FloorColumns* cols, const FloorGeometry& g) override {
    FrameRange fr;
    fr.lens_ms = static_cast<double>(t_ns) / 1e6;
    fr.used = cols != nullptr && std::string(status) == "used";
    if (fr.used) {
      if (g.w != lw_) {
        level_ = CameraModel(level_cfg_, g.w, g.h);
        lw_ = g.w;
      }
      BandPoint pm[kFloorBands], pl[kFloorBands];
      camera_band_points(*cols, g, g.cam, pm);
      camera_band_points(*cols, g, level_, pl);
      const double rel = (g.cam.mounted() ? g.cam.config().mount.gain : 1.0) * ctx_.pan_rad;
      fr.m = corridor_range(pm, cols->bands, rel, 0.0, 0.16);
      fr.l = corridor_range(pl, cols->bands, ctx_.pan_rad, 0.0, 0.16);
      for (int b = 0; b < cols->bands; ++b)
        if (cols->state[b] == kFloorFoot && cols->foot[b] == 0) ++fr.feet_at_bottom;
    }
    if (mapper_ != nullptr) fr.cr = mapper_->camera_range();
    frames.push_back(fr);
  }
  std::vector<FrameRange> frames;

 private:
  const Mapper* mapper_;
  CameraConfig level_cfg_;
  CameraModel level_;
  int lw_ = 0;
  FloorContext ctx_;
};

struct ClipRun {
  bool ok = false;
  std::vector<FrameRange> frames;
  std::uint64_t learned_start = 0, learned_sonar = 0, used = 0;
};

ClipRun run_clip(GreyDecoder* dec, const char* clip, bool no_sonar, int expose_pct) {
  ClipRun out;
  ReplayOptions opt;
  opt.decoder = dec;
  opt.threads = 2;
  rover_conf::Conf conf = rover::slam::defaults_old_mast();
  conf["slam_cam_mount"] = "pan";
  opt.core = core_config_from(conf);
  MapConfig mc = map_config_from(opt.core);
  mc.floor.enabled = true;
  mc.floor.camera = opt.core.camera;
  mc.floor.period_s = 0.01;
  if (no_sonar) {
    mc.floor.sonar_certifies = false;
    mc.floor.start_frames = 3;
  }
  mc.floor.follower.expose_pct = expose_pct;
  Mapper mapper(mc);
  MapFeed feed(&mapper);
  VectorSink sink;
  TeeSink tee(&sink, &feed);
  opt.state_tap = &feed;
  FloorFeed floor_feed(&mapper, dec, mc.floor.period_s);
  FloorReplayTap tap(&floor_feed, nullptr, nullptr);
  opt.frame_tap = &tap;
  Collect collect(opt.core.camera, &mapper);
  mapper.set_floor_observer(&collect);
  const ReplayResult r = replay_recording(std::string(ROVERSLAM_TESTDATA_DIR) + "/" + clip, opt, &tee);
  mapper.finish();
  out.ok = r.ok;
  out.frames = collect.frames;
  const FloorStats& s = mapper.floor()->stats();
  out.learned_start = s.learned_start;
  out.learned_sonar = s.learned_sonar;
  out.used = s.used;
  return out;
}

double median_of(std::vector<double> v);

void home_tape(GreyDecoder* dec) {
  // The home triangle's tape (rover-bot#149, docs/2026-12-10-go-home.md): on three REAL clips with the triangle in view (the ones test_home_marker
  // finds it in; the model is learned from the declared patch at the clip's start, as in real_clips) the camera layer's corridor reports a FOOT
  // in most frames, 8 to 12 bands wide, at the range the detector puts the triangle (to the foot's own quantisation: it reads 0.05 to 0.15 m
  // late, from the body's front). So a leg that ends at the foot stops 8 cm short of the tape, and the go-home final leg needs the exemption
  // (explorer.hpp, home_foot_exempt). If this test starts failing because the layer stopped reading the tape as a foot, the exemption is
  // harmless but no longer needed.
  struct Clip {
    const char* name;
    double tri_lo, tri_hi;  // the detector's range from the pivot, from test_home_marker
    double min_share;       // the share of the used frames with a foot
  };
  for (const Clip& c : {Clip{"real-home-marker-near", 0.85, 0.95, 0.9}, Clip{"real-home-marker-far", 1.0, 1.31, 0.8}, Clip{"real-home-marker-run4", 0.75, 0.85, 0.5}}) {
    const ClipRun r = run_clip(dec, c.name, true, 45);
    int used = 0, foot = 0;
    std::vector<double> ranges;
    for (const FrameRange& f : r.frames) {
      if (!f.used) continue;
      ++used;
      if (f.m.foot) {
        ++foot;
        ranges.push_back(f.m.range_m);
      }
    }
    check(used >= 10, (std::string(c.name) + ": the layer answers on the clip").c_str(), used, 10);
    check(foot >= c.min_share * used, (std::string(c.name) + ": the tape is read as a foot in most frames").c_str(), foot, c.min_share * used);
    const double med = median_of(ranges);
    check(med >= c.tri_lo - 0.10 && med <= c.tri_hi + 0.20, (std::string(c.name) + ": the foot is at the triangle's range").c_str(), med, c.tri_hi);
  }
}

double median_of(std::vector<double> v) {
  if (v.empty()) return -1;
  std::sort(v.begin(), v.end());
  return v[v.size() / 2];
}

void real_clips(GreyDecoder* dec) {
  for (const char* clip : {"real-tape-leg6", "real-tape-leg7", "real-tape-leg3"}) {
    const ClipRun r = run_clip(dec, clip, true, 45);
    check(r.ok && r.frames.size() >= 40, "the clip replays with the camera layer", static_cast<double>(r.frames.size()), 40);
    check(r.learned_start > 0 && r.learned_sonar == 0, "with no sonar certificate the model starts from the declared patch", static_cast<double>(r.learned_start), 1);
    check(r.used * 10 >= r.frames.size() * 8, "the follower answers on at least 80 % of the frames", static_cast<double>(r.used), static_cast<double>(r.frames.size()));
    // The measured camera's foot is farther than the level camera's, by the up-tilt.
    std::vector<double> ratios;
    for (const FrameRange& f : r.frames)
      if (f.used && f.m.foot && f.l.foot && f.l.range_m > 0.5) ratios.push_back(f.m.range_m / f.l.range_m);
    if (ratios.size() >= 10) check(median_of(ratios) > 1.2, "where the level camera reads 0.5 m or more, the measured camera's foot is over 1.2 times as far", median_of(ratios), 1.5);
  }
  // The 4 s leg (28 to 59.5 in on the tape, the bin's face about 1.2 m ahead at the end, the wall behind it): the nearest foot of the last
  // second is between 0.9 and 1.8 m (the study's median error is +0.2 to +0.4 m there: late, the dangerous side, which is why a foot is trusted only to 1 m).
  const ClipRun r6 = run_clip(dec, "real-tape-leg6", true, 45);
  std::vector<double> last;
  for (std::size_t i = r6.frames.size() > 12 ? r6.frames.size() - 12 : 0; i < r6.frames.size(); ++i)
    if (r6.frames[i].used && r6.frames[i].m.foot) last.push_back(r6.frames[i].m.range_m);
  check(last.size() >= 6, "the last second of the 4 s leg has feet", static_cast<double>(last.size()), 6);
  const double m6 = median_of(last);
  check(m6 > 0.9 && m6 < 1.8, "the 4 s leg's nearest foot at its end is 0.9 to 1.8 m (the bin is about 1.2 m)", m6, 1.2);
}

// The explorer's camera stop (explorer.hpp, camera_stop.hpp) run over a clip's frames: a stop is two frames in a row, with different seq, whose
// trusted foot is nearer than stop_range_m at the speed the explorer would drive (the cap). Returns the index of the frame that stops, or -1;
// `slow` counts the frames that would make it creep; `vouched` the frames that answered.
struct RuleRun {
  int stop = -1;
  int slow = 0, vouched = 0, frames = 0;
  double range_at_stop = 0, last_range = -1;
};

RuleRun apply_rule(const ClipRun& r, double v) {
  RuleRun out;
  CameraStopConfig cfg;
  cfg.near_approach = false;  // the far stop's per-frame rule (0.62 m from the lens): these clips pin its numbers; the close approach judges a remembered foot instead
  int run = 0;
  for (std::size_t i = 0; i < r.frames.size(); ++i) {
    const CameraRangeIn& c = r.frames[i].cr;
    ++out.frames;
    if (vouches(cfg, c, v)) ++out.vouched;
    if (foot_trusted(cfg, c)) out.last_range = c.range_m;
    if (foot_trusted(cfg, c) && c.range_m < slow_range_m(cfg, v)) ++out.slow;
    if (foot_trusted(cfg, c) && c.range_m < stop_range_m(cfg, v)) {
      if (++run >= 2 && out.stop < 0) {
        out.stop = static_cast<int>(i);
        out.range_at_stop = c.range_m;
      }
    } else {
      run = 0;
    }
  }
  return out;
}

void rule_on_clips(GreyDecoder* dec) {
  RuleRun by[6];
  const char* const clips[6] = {"real-tape-leg3", "real-tape-leg6", "real-tape-leg7", "real-straight", "real-x-a-creep", "real-x-leg1-chair"};
  for (int k = 0; k < 6; ++k) {
    const ClipRun r = run_clip(dec, clips[k], true, 45);
    // At the speed the rover really drives: 0.10 is asked, and 0.20 is the least it sustains (camera_stop.hpp effective_speed).
    by[k] = apply_rule(r, effective_speed(CameraStopConfig(), 0.10));
    if (k == 2 || k == 3) {
      for (const double v : {0.20, 0.30, 0.40, 0.50}) {
        const RuleRun s = apply_rule(r, v);
        std::printf("  %-16s at %.2f m/s: vouched %3d of %3d, slow %3d, stop %3d\n", clips[k], v, s.vouched, s.frames, s.slow, s.stop);
      }
    }
    const RuleRun& rr = by[k];
    std::printf("rule %-18s frames %3d answered %3d slow %3d stop %3d range_at_stop %.2f last trusted range %.2f\n", clips[k], rr.frames, rr.vouched, rr.slow,
                rr.stop, rr.range_at_stop, rr.last_range);
  }
  // Measured 2026-12-07 (docs/2026-12-07-camera-range.md, "The mode"): the rule on the real clips at the speed cap.
  // * tape-leg3 and -leg6 are open carpet with a tape measure lying on it: the follower calls the tape a foot at 0.55 to 0.58 m, so the rule STOPS
  //   them (the safe error, counted in the study). Pinned so that it is known and so that a change of it shows.
  //   (All of this is at the speed the rover really drives: 0.10 is asked, 0.20 is the least it sustains, so the stop is at 0.62 + 0.5 * 0.20 = 0.72 m.)
  check(by[0].stop >= 0 && by[0].range_at_stop < 0.72, "leg 3: the tape measure on the carpet stops the rule (a safe error)", by[0].range_at_stop, 0.71);
  check(by[1].stop >= 0 && by[1].range_at_stop < 0.72, "leg 6: the tape measure stops the rule (a safe error)", by[1].range_at_stop, 0.58);
  // * tape-leg7 ends 0.93 m short of the bin's face. With the follower's drift_c 24 the carpet's colour gradient put a false foot at 0.77 m (0.16 m short
  //   of the truth) and the rule stopped it on the last frames (0.69 m); with drift_c 40 (docs/2026-12-09-camera-stops-real.md) the foot is the bin's,
  //   the rule slows it on the way in and does NOT stop it 0.93 m short, which is right (the stop is 0.72 m).
  check(by[2].stop < 0, "leg 7, 0.93 m short of the bin: the rule does not stop it (the bin is beyond the stop distance)", by[2].stop, -1);
  check(by[2].last_range > 0.6 && by[2].last_range < 1.0, "leg 7: the last trusted foot is 0.6 to 1.0 m", by[2].last_range, 0.77);
  check(by[2].slow >= 10, "leg 7: the slow-down is asked on the way in", by[2].slow, 23);
  // * open carpet, 6.8 s straight (floor-05): never stops, slows on at most 4 frames (a foot at the 1.0 m edge, the slow-down's 1.0 m), vouched on every
  //   frame at 0.20 to 0.40 m/s, and on 4 of 69 at 0.50 m/s (the drive would be in pulses there).
  check(by[3].stop < 0 && by[3].slow <= 5, "open carpet: no stop, at most 5 slow frames", by[3].stop, -1);
  check(by[3].vouched == by[3].frames, "open carpet: the camera vouches on every frame at 0.20 m/s", by[3].vouched, by[3].frames);
  check(apply_rule(run_clip(dec, "real-straight", true, 45), 0.40).vouched == by[3].frames, "open carpet: and at 0.40 m/s");
  check(apply_rule(run_clip(dec, "real-straight", true, 45), 0.50).vouched * 4 <= by[3].frames, "open carpet at 0.50 m/s: the camera does not vouch (pulses)");
  // * x-a's last 4.2 s: the rover creeps up to a cardboard box and ends 19 cm from it. The rule stops it on the clip's first frames, with the camera at
  //   0.63 m (the box's face is about 0.55 m from the lens there): about 0.4 m of floor to spare at the 0.06 m/s it creeps.
  check(by[4].stop >= 0 && by[4].stop <= 10, "x-a: the box stops the rule within the first frames", by[4].stop, 5);
  check(by[4].range_at_stop > 0.4 && by[4].range_at_stop < 0.70, "x-a: the stop is at 0.4 to 0.7 m from the lens", by[4].range_at_stop, 0.63);
  // * x-leg1's last 8 s, under an armchair's thin frame: the picture is dark and the model describes little of it (the study's expected miss). The camera
  //   vouches on a small share of the frames only, so the "cannot vouch" rule (0.3 m of travel) ends the leg; the nine answers that there are put a foot at
  //   0.63 m and stop it there too. Either ends it before the chair; if a change makes the camera vouch on most of these frames it must be looked at.
  check(by[5].vouched * 4 <= by[5].frames, "x-leg1 under the chair: the camera vouches on at most a quarter of the frames", by[5].vouched, by[5].frames);
  check(by[5].stop >= 0, "x-leg1: the nine answers there are stop the rule", by[5].stop, 26);
}

}  // namespace

// The bins (recording 20261210-004214, 466.7 to 470.4 s after the run's start; docs/2026-12-09-close-approach.md): the rover stood about 0.4 m from two
// storage bins that filled the picture, and the layer said "model does not describe the floor" for every frame. The frames are sharp and lit
// (so the status is the picture's, not a dark or blurred frame's), and the statuses are the layer's own (a clip alone cannot reproduce them: the model is
// the run's, learned over 466 s; status.csv comes from the whole run replayed with the service's settings).
void bins(GreyDecoder* dec) {
  const std::string dir = std::string(ROVERSLAM_TESTDATA_DIR) + "/real-bins-nofloor/";
  int none = 0, used_in_drive = 0, rows = 0;
  {
    std::ifstream f(dir + "status.csv");
    std::string line;
    while (std::getline(f, line)) {
      if (line.empty() || line[0] == '#') continue;
      const double t = std::atof(line.c_str());
      ++rows;
      if (t < 466.6 || t > 470.5) continue;
      if (line.find("model does not describe the floor") != std::string::npos) ++none;
      if (line.find(",used") != std::string::npos) ++used_in_drive;
    }
  }
  check(rows >= 30 && none >= 25 && used_in_drive == 0, "bins: from 466.6 s on, every frame is 'model does not describe the floor' and none is used", none, 25);
  for (const char* name : {"bins-466.7.jpg", "bins-467.5.jpg", "bins-468.6.jpg", "bins-470.4.jpg"}) {
    std::ifstream f(dir + name, std::ios::binary);
    const std::vector<char> jpg((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    std::vector<unsigned char> grey(700 * 500);
    int w = 0, h = 0;
    const bool ok = !jpg.empty() && dec->decode_half_grey(reinterpret_cast<const unsigned char*>(jpg.data()), jpg.size(), grey.data(), grey.size(), &w, &h);
    check(ok && w > 100 && h > 100, "bins: the frame decodes", ok ? w : 0, 100);
    if (!ok) continue;
    double sum = 0, grad = 0;
    for (int y = 0; y < h; ++y)
      for (int x = 0; x < w; ++x) {
        const double g = grey[static_cast<std::size_t>(y * w + x)];
        sum += g;
        if (x > 0) grad += std::fabs(g - grey[static_cast<std::size_t>(y * w + x - 1)]);
      }
    const double mean = sum / (w * h), sharp = grad / (w * h);
    std::printf("  bins frame %s: mean grey %.0f, mean horizontal gradient %.2f\n", name, mean, sharp);
    check(mean >= 40 && mean <= 215, "bins: the frame is lit (neither dark nor blown out)", mean, 40);
    check(sharp >= 1.0, "bins: the frame is sharp (it has edges, it is not a smear)", sharp, 1.0);
  }
}

// The floor probe (floor_probe.hpp, tools/floor_model_probe.py, docs/2026-12-10-doorway.md) on a real clip: it writes the model's prototypes and a verdict per
// cell of the nearest rows, and its verdict agrees with the layer's own: a frame the layer followed ("used") has at least mismatch_min of the bands'
// nearest cells held by a prototype, one it refused as "model does not describe the floor" has fewer. (The probe's exposure gain is found after the
// frame's own learning step, so a frame at the edge may differ: 95 % must agree.)
void probe_check(GreyDecoder* dec) {
  ReplayOptions opt;
  opt.decoder = dec;
  opt.threads = 2;
  rover_conf::Conf conf = rover::slam::defaults_old_mast();
  conf["slam_cam_mount"] = "pan";
  opt.core = core_config_from(conf);
  MapConfig mc = map_config_from(opt.core);
  mc.floor.enabled = true;
  mc.floor.camera = opt.core.camera;
  mc.floor.period_s = 0.01;
  mc.floor.sonar_certifies = false;
  mc.floor.start_frames = 3;
  mc.floor.follower.expose_pct = 45;
  Mapper mapper(mc);
  MapFeed feed(&mapper);
  VectorSink sink;
  TeeSink tee(&sink, &feed);
  opt.state_tap = &feed;
  FloorFeed floor_feed(&mapper, dec, mc.floor.period_s);
  Collect collect(opt.core.camera, &mapper);
  std::FILE* out = std::tmpfile();
  check(out != nullptr, "probe: a temporary file");
  if (out == nullptr) return;
  FloorProbe probe(mapper.floor(), dec, out, 0.0, 1e6, 40, &collect, nullptr);
  FloorReplayTap tap(&floor_feed, &probe, nullptr);
  opt.frame_tap = &tap;
  mapper.set_floor_observer(&probe);
  const ReplayResult r = replay_recording(std::string(ROVERSLAM_TESTDATA_DIR) + "/real-tape-leg6", opt, &tee);
  mapper.finish();
  check(r.ok, "probe: the clip replays");
  std::rewind(out);
  char line[256];
  int frames = 0, agree = 0, judged = 0, protos = 0, rows0 = 0, in0 = 0, cells = 0;
  bool used = false, refused = false;
  const auto close_frame = [&]() {
    if (frames == 0 || rows0 == 0) return;
    const double share = static_cast<double>(in0) / rows0;
    if (used || refused) {
      ++judged;
      if ((used && share >= mc.floor.mismatch_min - 1e-9) || (refused && share < mc.floor.mismatch_min + 1e-9)) ++agree;
    }
  };
  while (std::fgets(line, sizeof line, out) != nullptr) {
    if (line[0] == 'P') {
      close_frame();
      ++frames;
      used = std::strstr(line, " used ") != nullptr;
      refused = std::strstr(line, "model does not describe the floor") != nullptr;
      rows0 = in0 = 0;
    } else if (line[0] == 'M') {
      ++protos;
    } else if (line[0] == 'C') {
      ++cells;
      int row = -1, band = -1, y = 0, cu = 0, cv = 0, t = 0, in = 0;
      if (std::sscanf(line, "C %d %d %d %d %d %d %d", &row, &band, &y, &cu, &cv, &t, &in) == 7 && row == 0) {
        ++rows0;
        in0 += in;
      }
    }
  }
  close_frame();
  std::fclose(out);
  check(frames >= 40, "probe: it wrote the frames the layer dealt with", frames, 40);
  check(protos >= frames && cells >= frames * 40, "probe: prototypes and the cells of 40 rows for each frame", cells, frames * 40.0);
  check(judged >= 30 && agree * 100 >= judged * 95, "probe: its verdict on the nearest row agrees with the layer's 'used' / 'model does not describe the floor'", agree, judged);
}

int main() {
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  TjDecoder dec;
  if (!dec.ok()) {
    std::fputs("test_camera_range: turbojpeg unusable\n", stderr);
    return 1;
  }
#else
  LibjpegDecoder dec;
#endif
  geometry();
  corridor();
  exposure();
  real_clips(&dec);
  home_tape(&dec);
  rule_on_clips(&dec);
  bins(&dec);
  probe_check(&dec);
  if (failures != 0) {
    std::fprintf(stderr, "test_camera_range: %d failures\n", failures);
    return 1;
  }
  std::puts("test_camera_range: ok");
  return 0;
}
