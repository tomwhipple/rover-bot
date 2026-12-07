// The odometry filter on four cuts of the real rover's first drives on carpet (2026-12-06), with the shipped
// defaults (rover_conf::defaults(): the camera's height and focal length, the pan lag, the real-rover motor
// profile). There is no ground truth for them (docs/2026-12-06-slam-odometry-real-floor.md); what is asserted is
// what is known independently of the filter:
//   * real-stall (floor-03, 97 to 103 s): PWM 52 forward on the carpet for 10 s and the rover did not move (the owner
//     watched; the lab camera shows it in the same place), with the head sweeping +-20 degrees. STUCK is raised within
//     2 s of the wheels being driven, and the gains are not taught zero grip by it.
//   * real-cruise (floor-02, 13 to 17 s): a wander cruise that moved (the floor fit's forward motion sums to 118 mm over
//     it, the head sweeping): no STUCK, and the filter's path is of that order.
//   * real-pivots (floor-04-pivots, 12 to 19 s): head centred, a left and a right pivot of 1.5 s at command 0.45. The
//     far field (camera less head), which agrees with the gyro within 1 % on these, turned +49 and -92 degrees; the
//     filter's turn over each pivot is within 10 degrees of it.
//   * real-straight (floor-05-straight, 10 to 17 s): forward then reverse 2 s at 0.45: no STUCK, and the gains end with the
//     left above the right (the right wheel is the weaker one, 0.68 to 0.77 of the left's, in every real recording).
// The clips are the data the thresholds were tuned on (floor-02, floor-04, floor-05) and, for the stall, the one that
// timed STUCK (floor-03); they say that the filter does not regress on the real floor, not that it generalises.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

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

const std::string& data_dir() {
  static const std::string d = [] {
    const char* env = std::getenv("ROVERSLAM_TESTDATA");
    return std::string(env != nullptr ? env : ROVERSLAM_TESTDATA_DIR);
  }();
  return d;
}

bool g_mounted = false;  // the clips again with the camera on its head's tilted axis (slam_cam_mount = pan)

bool run_clip(GreyDecoder* dec, const char* name, std::vector<FrameResult>* res) {
  ReplayOptions opt;
  opt.decoder = dec;
  opt.threads = 2;
  rover_conf::Conf conf = rover_conf::defaults();
  if (g_mounted) conf["slam_cam_mount"] = "pan";
  opt.core = core_config_from(conf);
  VectorSink keep;
  const ReplayResult r = replay_recording(data_dir() + "/" + name, opt, &keep);
  if (!r.ok) {
    std::fprintf(stderr, "FAIL: replay of %s: %s\n", name, r.error.c_str());
    ++failures;
    return false;
  }
  *res = keep.results;
  return !res->empty();
}

double deg(double rad) { return rad * 180.0 / kPi; }

bool any_stuck(const std::vector<FrameResult>& res) {
  for (const FrameResult& f : res)
    if (f.odom.flags & kFlagStuck) return true;
  return false;
}

// The filter's heading change and the far field's turn (the camera's turn less the head's, where valid) over the frames
// whose command turns the given way, from the frame before the first to the last.
struct Pivot {
  double far_deg = 0, odom_deg = 0;
  int frames = 0;
};
Pivot pivot(const std::vector<FrameResult>& res, int sign) {
  Pivot p;
  double h0 = 0, h1 = 0;
  for (std::size_t i = 0; i < res.size(); ++i) {
    const FrameResult& f = res[i];
    const bool in = f.command_valid && f.cmd_angular * sign > 0.1;
    if (!in) continue;
    if (p.frames == 0) h0 = i > 0 ? res[i - 1].odom.heading : 0.0;
    h1 = f.odom.heading;
    ++p.frames;
    if (f.body_turn_valid) p.far_deg += deg(f.cam_minus_head_rad);
  }
  p.odom_deg = deg(h1 - h0);
  return p;
}

// Two of the straight drives along a tape (2026-12-07, docs/2026-12-07-tape-drive.md): 800 mm in 4 s and 343 mm in 2 s on the same carpet, the
// camera's lens read against the tape by eye, each reading good to about 25 mm. With the floor scale of 1 (the geometry as it stood) the
// estimate read 0.65 and 0.65 of them; with the shipped factor it is within 50 mm (two readings' worst case) of the tape. The clips are
// cropped (1.5 s before the drive to the stop and a little after), which moves the end by up to a few centimetres against the whole
// recording's replay (the filter is a different run); the bound is the reading error, not the filter's repeatability.
void run_tape(GreyDecoder* dec) {
  struct Leg {
    const char* name;
    double tape_mm;
  };
  const Leg legs[] = {{"real-tape-leg6", 800.0}, {"real-tape-leg7", 343.0}};
  for (const Leg& leg : legs) {
    double end_mm[2] = {0, 0};
    for (int i = 0; i < 2; ++i) {
      ReplayOptions opt;
      opt.decoder = dec;
      opt.threads = 2;
      rover_conf::Conf conf = rover_conf::defaults();
      if (i == 1) conf["slam_floor_scale_permille"] = "1000";  // the old configuration
      opt.core = core_config_from(conf);
      VectorSink keep;
      const ReplayResult r = replay_recording(data_dir() + "/" + leg.name, opt, &keep);
      if (!r.ok || keep.results.empty()) {
        std::fprintf(stderr, "FAIL: replay of %s: %s\n", leg.name, r.error.c_str());
        ++failures;
        return;
      }
      end_mm[i] = 1000.0 * keep.results.back().odom.x;
    }
    std::printf("%-15s tape %.0f mm: shipped scale %.0f mm (%+.0f), scale 1 %.0f mm (%+.0f)\n", leg.name, leg.tape_mm, end_mm[0],
                end_mm[0] - leg.tape_mm, end_mm[1], end_mm[1] - leg.tape_mm);
    check(std::fabs(end_mm[0] - leg.tape_mm) <= 50.0, "the shipped configuration is within the reading error of the tape", end_mm[0], leg.tape_mm);
    check(std::fabs(end_mm[1] - leg.tape_mm) > 50.0, "the old configuration (scale 1) was not", end_mm[1], leg.tape_mm);
  }
}

void run_clips(GreyDecoder& dec) {
  std::vector<FrameResult> res;

  if (run_clip(&dec, "real-stall", &res)) {
    double t_drive = -1, t_stuck = -1;
    for (const FrameResult& f : res) {
      const double t = static_cast<double>(f.t_ns) / 1e9;
      if (t_drive < 0 && f.odom.driven) t_drive = t;
      if (t_stuck < 0 && (f.odom.flags & kFlagStuck)) t_stuck = t;
    }
    const FrameResult& last = res.back();
    std::printf("real-stall     driven from %.2f s, STUCK at %.2f s (%.2f s later), gains %.3f / %.3f, path %.0f mm\n", t_drive, t_stuck,
                t_stuck - t_drive, last.odom.gain_l, last.odom.gain_r, 1000 * std::hypot(last.odom.x, last.odom.y));
    check(t_drive >= 0 && t_stuck >= 0, "STUCK is raised on the stall", t_stuck, 0);
    check(t_stuck - t_drive <= 2.0, "within 2 s of the wheels being driven", t_stuck - t_drive, 2.0);
    check(last.odom.gain_l > 0.05 && last.odom.gain_r > 0.03, "the stall does not teach the gains zero grip", last.odom.gain_l, 0.05);
    check(last.odom.gain_l > last.odom.gain_r, "gains end with the left above the right", last.odom.gain_l, last.odom.gain_r);
  }

  if (run_clip(&dec, "real-cruise", &res)) {
    const FrameResult& last = res.back();
    const double path = 1000 * std::hypot(last.odom.x, last.odom.y);
    std::printf("real-cruise    STUCK %s, path %.0f mm, gains %.3f / %.3f\n", any_stuck(res) ? "yes" : "no", path, last.odom.gain_l,
                last.odom.gain_r);
    check(!any_stuck(res), "no STUCK in a cruise that moved");
    // the displacement (the cruise curves right at 7 to 11 deg/s, so it is shorter than the floor fit's 118 mm of path)
    check(path > 30 && path < 400, "the rover is placed as having moved", path, 118);
    check(last.odom.gain_l > last.odom.gain_r, "gains end with the left above the right", last.odom.gain_l, last.odom.gain_r);
  }

  if (run_clip(&dec, "real-pivots", &res)) {
    const Pivot l = pivot(res, +1), r = pivot(res, -1);
    std::printf("real-pivots    left: far field %+.1f deg, filter %+.1f; right: far field %+.1f deg, filter %+.1f\n", l.far_deg, l.odom_deg,
                r.far_deg, r.odom_deg);
    check(l.far_deg > 40 && r.far_deg < -80, "the far field saw the two pivots", l.far_deg, 49);
    check(std::fabs(l.odom_deg - l.far_deg) <= 10.0, "the left pivot is within 10 degrees of the far field's", l.odom_deg, l.far_deg);
    check(std::fabs(r.odom_deg - r.far_deg) <= 10.0, "the right pivot is within 10 degrees of the far field's", r.odom_deg, r.far_deg);
    check(!any_stuck(res), "no STUCK on pivots that turned");
  }

  if (run_clip(&dec, "real-straight", &res)) {
    const FrameResult& last = res.back();
    std::printf("real-straight  STUCK %s, gains %.3f / %.3f\n", any_stuck(res) ? "yes" : "no", last.odom.gain_l, last.odom.gain_r);
    check(!any_stuck(res), "no STUCK on a straight pair that moved");
    check(last.odom.gain_l > last.odom.gain_r, "gains end with the left above the right", last.odom.gain_l, last.odom.gain_r);
  }

}

}  // namespace

int main() {
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  TjDecoder dec;
  if (!dec.ok()) {
    std::fputs("test_odometry_real: turbojpeg unusable\n", stderr);
    return 1;
  }
#else
  LibjpegDecoder dec;
#endif
  {  // the settings: the default is the level camera, the twin's profile is not touched, the mount sets what the legacy fields report
    const CoreConfig lv = core_config_from(rover_conf::defaults());
    check(!lv.camera.mounted && lv.camera.tilt_deg == 0.0 && lv.odom.pan_turn_gain == 0.87 && lv.odom.head_ahead_m > 0.0799 && lv.odom.head_ahead_m < 0.0801,
          "the default camera is the level model and the rover's head constants", lv.odom.pan_turn_gain, 0.87);
    rover_conf::Conf tw = rover_conf::defaults();
    tw["slam_odom_profile"] = "twin";
    const CoreConfig tc = core_config_from(tw);
    check(!tc.camera.mounted && tc.odom.pan_turn_gain == 1.0 && tc.odom.pan_lever_left_m == 0.05, "the twin profile is the level model and the twin's constants");
    rover_conf::Conf pm = rover_conf::defaults();
    pm["slam_cam_mount"] = "pan";
    const CoreConfig pc = core_config_from(pm);
    check(pc.camera.mounted, "slam_cam_mount = pan mounts the camera");
    check(std::fabs(pc.camera.tilt_deg + 4.7) < 0.05 && std::fabs(pc.camera.roll_deg - 2.1) < 0.2,
          "the legacy tilt and roll are the attitude at pan 0 (up 4.7, right side down 2.1 degrees)", pc.camera.tilt_deg, -4.7);
    check(std::fabs(pc.odom.head_ahead_m - 0.08) < 1e-9, "the pan axis stays where it was (130 mm - 50 mm)", pc.odom.head_ahead_m, 0.08);
    check(pc.odom.pan_turn_gain == 0.985 && pc.odom.pan_lever_fwd_m == 0.07, "the mounted camera's head constants", pc.odom.pan_turn_gain, 0.985);
  }
  {  // the floor scale: the real rover's, fitted to the taped drives; the twin's camera is true and keeps 1
    check(std::fabs(core_config_from(rover_conf::defaults()).camera.floor_scale - 1.35) < 1e-9, "the shipped floor scale is 1.35", 0, 1.35);
    rover_conf::Conf tw = rover_conf::defaults();
    tw["slam_odom_profile"] = "twin";
    check(core_config_from(tw).camera.floor_scale == 1.0, "the twin keeps a floor scale of 1", core_config_from(tw).camera.floor_scale, 1.0);
    check(geometry_text(core_config_from(rover_conf::defaults()).camera).find("fitted to taped drives 2026-12-07") != std::string::npos,
          "the start-up line says where the scale comes from");
  }
  run_tape(&dec);
  std::puts("the shipped defaults (slam_cam_mount = level):");
  run_clips(dec);
  std::puts("the camera on its tilted pan axis (slam_cam_mount = pan):");
  g_mounted = true;
  run_clips(dec);
  if (failures != 0) {
    std::fprintf(stderr, "test_odometry_real: %d failures\n", failures);
    return 1;
  }
  std::puts("test_odometry_real: ok");
  return 0;
}
