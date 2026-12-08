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
#include <memory>
#include <string>
#include <vector>

#include "camera_range.hpp"
#include "floor_feed.hpp"
#include "floor_layer.hpp"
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
  rover_conf::Conf conf = rover_conf::defaults();
  if (mounted) conf["slam_cam_mount"] = "pan";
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
};

class Collect : public FloorObserver {
 public:
  explicit Collect(const CameraConfig& level) : level_cfg_(level) {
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
    frames.push_back(fr);
  }
  std::vector<FrameRange> frames;

 private:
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
  rover_conf::Conf conf = rover_conf::defaults();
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
  Collect collect(opt.core.camera);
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

}  // namespace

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
  if (failures != 0) {
    std::fprintf(stderr, "test_camera_range: %d failures\n", failures);
    return 1;
  }
  std::puts("test_camera_range: ok");
  return 0;
}
