// The floor seam classifier (floor_seam.hpp, docs/2026-12-10-floor-seam.md) and what a seam does, on clips of the real rover, replayed through the
// camera layer the way the service runs it (no sonar certificate, a model declared from the first frames, exposure compensation, the far-floor hold):
//   * real-seam-doorway-a, -b, -c: cut from the doorway runs (20261210-185958, -190556, -190244): the lab's beige carpet meets the hallway's darker
//     one at the sill. The classifier finds the seam in the body's corridor in some frames, at 0.8 to 1.0 m from the lens;
//   * real-straight, real-x-leg1-chair, real-home-marker-near, real-tape-leg3 and -leg6 (the committed clips with a bin, a chair's legs, the yellow tape
//     on the carpet): no seam in the body's corridor in any frame;
//   * with seam_act a seam's bands are CLEAR up to the line (no foot, so no capsule) and the explorer's input says "seam"; without it nothing changes.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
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

struct Result {
  bool ok = false;
  int frames = 0, used = 0, seam_frames = 0, seam_corridor_frames = 0, act_seam_frames = 0, act_foot_frames = 0;
  double nearest_seam_m = 1e9;
  std::uint64_t seam_found = 0;
};

class Watch : public FloorObserver {
 public:
  Watch(const Mapper* mapper, const CameraConfig&) : mapper_(mapper) {}
  void on_floor_context(std::int64_t, const FloorContext& c) override { ctx_ = c; }
  void on_floor_frame(std::int64_t, const char* status, const FloorColumns* cols, const FloorGeometry& g) override {
    ++r.frames;
    if (cols == nullptr || std::strcmp(status, "used") != 0) return;
    ++r.used;
    const FloorLayer* fl = mapper_->floor();
    const SeamResult& sr = fl->last_seam();
    if (sr.n_seam_bands > 0) ++r.seam_frames;
    BandPoint pts[kFloorBands];
    camera_band_points(*cols, g, g.cam, pts);
    const double rel = (g.cam.mounted() ? g.cam.config().mount.gain : 1.0) * ctx_.pan_rad;
    const double c = std::cos(rel), s = std::sin(rel);
    bool in_corridor = false;
    for (int b = 0; b < cols->bands; ++b) {
      if (!sr.seam[b]) continue;
      // (with seam_act the column is CLEAR up to the line: the place is the line's, from the seam row)
      const double ay = s * static_cast<double>(pts[b].x) + c * static_cast<double>(pts[b].y);
      r.nearest_seam_m = std::min(r.nearest_seam_m, static_cast<double>(pts[b].x));
      if (std::fabs(ay) <= 0.10) in_corridor = true;
    }
    if (in_corridor) ++r.seam_corridor_frames;
    const CameraRangeIn& cr = mapper_->camera_range();
    if (cr.seam) ++r.act_seam_frames;
    if (cr.foot) ++r.act_foot_frames;
  }
  Result r;

 private:
  const Mapper* mapper_;
  FloorContext ctx_;
};

Result run_clip(GreyDecoder* dec, const char* clip, bool act) {
  ReplayOptions opt;
  opt.decoder = dec;
  opt.threads = 2;
  rover_conf::Conf conf = rover::slam::defaults_old_mast();
  conf["slam_cam_mount"] = "pan";
  opt.core = core_config_from(conf);
  MapConfig mc = map_config_from(opt.core);
  mc.floor.enabled = true;
  mc.floor.camera = opt.core.camera;
  mc.floor.period_s = 0.1;  // (the service's)
  mc.floor.sonar_certifies = false;
  mc.floor.start_frames = 3;
  mc.floor.follower.expose_pct = 45;
  mc.floor.far_confirm_m = 0.75;
  mc.floor.declare_strip = true;
  mc.floor.seam.enabled = true;
  mc.floor.seam_act = act;
  Mapper mapper(mc);
  MapFeed feed(&mapper);
  VectorSink sink;
  TeeSink tee(&sink, &feed);
  opt.state_tap = &feed;
  FloorFeed floor_feed(&mapper, dec, mc.floor.period_s);
  FloorReplayTap tap(&floor_feed, nullptr, nullptr);
  opt.frame_tap = &tap;
  Watch watch(&mapper, opt.core.camera);
  mapper.set_floor_observer(&watch);
  const ReplayResult rr = replay_recording(std::string(ROVERSLAM_TESTDATA_DIR) + "/" + clip, opt, &tee);
  mapper.finish();
  Result out = watch.r;
  out.ok = rr.ok;
  out.seam_found = mapper.floor()->stats().seam_found;
  return out;
}

// --probe FILE...: the classifier on single JPEGs (the lab server's video of the hand-driven rover, which has no recording): the floor model is learned
// from each frame's own bottom rows, as the first frames of a run do. Prints one line per file for tools/seam_hand.py.
void probe_files(GreyDecoder* dec, int n, char** files) {
  std::vector<unsigned char> rgb(static_cast<std::size_t>(kFloorMaxW) * 300 * 3);
  auto feat = std::make_unique<FloorFeatures>();
  auto cols = std::make_unique<FloorColumns>();
  for (int i = 0; i < n; ++i) {
    std::FILE* f = std::fopen(files[i], "rb");
    if (f == nullptr) continue;
    std::vector<unsigned char> jpg;
    unsigned char buf[4096];
    std::size_t k;
    while ((k = std::fread(buf, 1, sizeof buf, f)) > 0) jpg.insert(jpg.end(), buf, buf + k);
    std::fclose(f);
    int w = 0, h = 0;
    if (!dec->decode_half_rgb(jpg.data(), jpg.size(), rgb.data(), rgb.size(), &w, &h)) continue;
    rover_conf::Conf conf = rover::slam::defaults_old_mast();
    conf["slam_cam_mount"] = "pan";
    CameraConfig cc = core_config_from(conf).camera;
    FloorParams prm;
    prm.expose_pct = 45;
    FloorGeometry g;
    if (!g.set(CameraModel(cc, w, h), w, h, prm)) continue;
    g.set_pan(0.0);
    floor_features(rgb.data(), g, feat.get());
    FloorModel model;
    std::uint8_t mask[kFloorBands];
    for (int b = 0; b < g.bands; ++b) mask[b] = 1;
    model.learn(*feat, prm, mask, 0, prm.patch_rows, true);
    floor_follow(*feat, model, prm, cols.get());
    BandPoint pts[kFloorBands];
    camera_band_points(*cols, g, g.cam, pts);
    SeamParams sp;
    sp.enabled = true;
    SeamResult sr;
    floor_seam_classify(*feat, *cols, model, g, prm, sp, pts, &sr);
    std::printf("%s feet %d seam_bands %d seam_m %.2f\n", files[i], cols->n_foot, sr.n_seam_bands, sr.seam_range_m);
  }
}

}  // namespace

int main(int argc, char** argv) {
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  TjDecoder dec;
  if (!dec.ok()) {
    std::fputs("test_floor_seam: turbojpeg unusable\n", stderr);
    return 1;
  }
#else
  LibjpegDecoder dec;
#endif
  if (argc > 2 && std::strcmp(argv[1], "--probe") == 0) {
    probe_files(&dec, argc - 2, argv + 2);
    return 0;
  }
  for (const char* clip : {"real-seam-doorway-b"}) {
    const Result r = run_clip(&dec, clip, false);
    std::printf("  %-22s frames %3d used %3d: seam in %3d frames, nearest %.2f m\n", clip, r.frames, r.used, r.seam_frames, r.nearest_seam_m);
    check(r.ok, clip);
    // The doorway clip's result is LOGGED, not asserted: the classifier flickers (5 of 166 followed frames of the run, none at all under the floor
    // model's chroma limit 32) and is not a usable trigger (docs/2026-12-10-floor-seam.md). What is deterministic is asserted:
    // Not acting: the explorer's input is exactly what it was.
    check(r.act_seam_frames == 0, "observe: the explorer's input never says seam", r.act_seam_frames, 0);
    const Result a = run_clip(&dec, clip, true);
    std::printf("  %-22s cross: the explorer's input says seam in %d frames\n", clip, a.act_seam_frames);
    check(a.act_foot_frames <= r.act_foot_frames, "cross: the seam's bands are never more feet than without it", a.act_foot_frames, r.act_foot_frames);
    check(a.act_seam_frames == 0 || r.seam_frames > 0, "cross says seam only where the classifier found one", a.act_seam_frames, 0);
  }
  for (const char* clip : {"real-straight", "real-x-leg1-chair", "real-home-marker-near", "real-tape-leg3", "real-tape-leg6", "real-tape-leg7"}) {
    const Result r = run_clip(&dec, clip, false);
    std::printf("  %-22s frames %3d used %3d: seam in %3d frames, in the corridor in %3d\n", clip, r.frames, r.used, r.seam_frames, r.seam_corridor_frames);
    check(r.ok, clip);
    check(r.seam_corridor_frames == 0, "real feet and open carpet: no seam in the body's corridor", r.seam_corridor_frames, 0);
  }
  if (failures != 0) {
    std::fprintf(stderr, "test_floor_seam: %d failures\n", failures);
    return 1;
  }
  std::puts("test_floor_seam: ok");
  return 0;
}
