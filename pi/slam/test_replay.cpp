// Replay test on real data: pi/slam/testdata/pan-sweep-3s is 3 s of the head's pan sweep of the
// recording wheels-up-03 (2026-12-06, the rover on a stand; 45 frames, the bus, the IMU), cut by
// slam-cut. The library is run over it by replay_recording, the same path as slam-replay, and its
// outputs are held to bounds taken from the full recording's evidence (docs/2026-12-06-slam-front-end.md):
//   * every frame gets a result, the far field is found on nearly all, the floor motion is not
//     claimed (the body is still);
//   * the image's far-field turn follows the head's pan change from State, scale 1 within 10 %;
//   * the gyro sees a still body: each frame's turn is under 0.05 deg;
//   * two replays give the same CSV bytes, and so do one OpenCV thread and two.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <utility>
#include <vector>

#include "replay.hpp"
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

struct Out {
  ReplayResult res;
  std::vector<FrameResult> frames;
  std::string csv;
};

Out run(GreyDecoder* dec, int threads, const std::vector<std::pair<std::int64_t, std::int64_t>>& cuts = {}) {
  Out o;
  ReplayOptions opt;
  opt.decoder = dec;
  opt.threads = threads;
  opt.gyro_cuts = cuts;
  VectorSink keep;
  // The CSV goes to a temporary file so that its bytes can be compared.
  std::FILE* f = std::tmpfile();
  if (f == nullptr) {
    std::fputs("FAIL: no tmpfile\n", stderr);
    ++failures;
    return o;
  }
  CsvSink csv(f, false);
  TeeSink tee(&keep, &csv);
  // ROVERSLAM_TESTDATA: where pan-sweep-3s is, when not at the build's source tree (on the Pi).
  const char* env = std::getenv("ROVERSLAM_TESTDATA");
  o.res = replay_recording(std::string(env != nullptr ? env : ROVERSLAM_TESTDATA_DIR) + "/pan-sweep-3s", opt, &tee);
  o.frames = keep.results;
  std::fflush(f);
  check(std::fseek(f, 0, SEEK_SET) == 0, "seek to the start of the CSV");
  char buf[4096];
  std::size_t n;
  while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) o.csv.append(buf, n);
  std::fclose(f);
  return o;
}

}  // namespace

int main() {
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  TjDecoder dec;
  if (!dec.ok()) {
    std::fputs("test_replay: turbojpeg unusable\n", stderr);
    return 1;
  }
#else
  LibjpegDecoder dec;
#endif
  const Out a = run(&dec, 2);
  check(a.res.ok, a.res.error.c_str());
  if (!a.res.ok) return 1;
  check(a.res.frames_read == 45, "45 frames read", static_cast<double>(a.res.frames_read), 45);
  check(a.res.decode_failures == 0, "all decode", static_cast<double>(a.res.decode_failures), 0);
  check(a.res.width == 324 && a.res.height == 243, "at half size", a.res.width, 324);
  check(a.res.imu_read > 300, "the IMU samples are fed", static_cast<double>(a.res.imu_read), 300);
  check(a.res.bus_read > 30, "so is the bus", static_cast<double>(a.res.bus_read), 30);
  check(a.frames.size() == 45, "a result per frame", static_cast<double>(a.frames.size()), 45);

  int far_valid = 0, gyro_valid = 0, pan_valid = 0, still_claimed = 0;
  double sxy = 0, sxx = 0, max_gyro = 0;
  int min_kept = 1000;
  for (std::size_t i = 1; i < a.frames.size(); ++i) {
    const FrameResult& r = a.frames[i];
    min_kept = std::min(min_kept, r.cam.kept_total);
    if (r.cam.far_valid) ++far_valid;
    if (r.cam.no_motion) ++still_claimed;
    if (r.gyro_valid) {
      ++gyro_valid;
      max_gyro = std::max(max_gyro, std::fabs(rad_to_deg(r.gyro_turn_rad)));
    }
    if (r.pan_valid) ++pan_valid;
    if (r.cam.far_valid && r.pan_valid && std::fabs(rad_to_deg(r.pan_change_rad)) > 0.5) {
      sxy += rad_to_deg(r.cam.far_turn_rad) * rad_to_deg(r.pan_change_rad);
      sxx += rad_to_deg(r.pan_change_rad) * rad_to_deg(r.pan_change_rad);
    }
  }
  check(far_valid >= 40, "the far field is found on nearly all frames", far_valid, 40);
  check(gyro_valid >= 42, "the gyro covers nearly all", gyro_valid, 42);
  check(pan_valid >= 43, "the pan is known", pan_valid, 43);
  check(max_gyro < 0.05, "the gyro sees a still body", max_gyro, 0.05);
  check(min_kept >= 12, "points are kept through the sweep", min_kept, 12);
  check(still_claimed <= 6, "'no motion' is rare while the head sweeps", still_claimed, 6);
  const double scale = sxx > 0 ? sxy / sxx : 0;
  std::printf("  image turn / pan change, through the origin: %.4f (full recording: 1.019 at lag 0)\n", scale);
  check(std::fabs(scale - 1.0) < 0.1, "the image turn follows the head's pan change, scale within 10 %", scale, 1.0);
  for (std::size_t i = 1; i < a.frames.size(); ++i) {
    if (a.frames[i].cam.floor_valid && a.frames[i].cam.floor_inliers > 0) {
      // The floor is still: whatever the fit says it is small (the head's pan moves the floor view, so
      // this is only a sanity bound on the fit's own output, in mm).
      check(std::fabs(a.frames[i].cam.floor_fwd_m) < 0.2, "floor motion is finite", a.frames[i].cam.floor_fwd_m, 0);
    }
  }

  // Replaying again, and with another thread count, gives the same bytes.
  const Out b = run(&dec, 2);
  check(a.csv == b.csv && !a.csv.empty(), "two replays give identical CSV bytes");
  const Out c = run(&dec, 1);
  check(a.csv == c.csv, "one OpenCV thread gives the same CSV bytes as two");

  // A hole cut into the IMU (ReplayOptions::gyro_cuts): its frames have no gyro, the ones well clear of it have it as before, nothing else moves.
  const std::int64_t c0 = a.frames[15].t_ns, c1 = c0 + 300000000;
  const Out g = run(&dec, 2, {{c0, c1}});
  check(g.frames.size() == a.frames.size(), "a gyro cut leaves the frames alone", static_cast<double>(g.frames.size()), static_cast<double>(a.frames.size()));
  int inside = 0, inside_gyro = 0, clear_changed = 0;
  for (std::size_t i = 1; i < a.frames.size() && i < g.frames.size(); ++i) {
    const std::int64_t t = a.frames[i].t_ns;
    if (t > c0 + 100000000 && t <= c1) {
      ++inside;
      if (g.frames[i].gyro_valid) ++inside_gyro;
    } else if ((t <= c0 || t > c1 + 200000000) && g.frames[i].gyro_valid != a.frames[i].gyro_valid) {
      ++clear_changed;
    }
  }
  check(inside >= 2 && inside_gyro == 0, "no frame in the cut has a gyro", inside_gyro, 0);
  check(clear_changed == 0, "and the frames clear of it have theirs", clear_changed, 0);

  if (failures != 0) {
    std::fprintf(stderr, "test_replay: %d failures\n", failures);
    return 1;
  }
  std::puts("test_replay: ok");
  return 0;
}
