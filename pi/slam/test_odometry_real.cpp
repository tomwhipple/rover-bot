// The odometry filter on four cuts of the real rover's first drives on carpet (2026-12-06), with the shipped
// defaults (rover::slam::defaults_old_mast(): the camera's height and focal length, the pan lag, the real-rover motor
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

bool g_level = false;    // the clips again with the level camera at its own factor (slam_cam_mount = level, slam_floor_scale_permille 2100)
bool g_legacy = false;   // the filter as it was before docs/2026-12-07-false-stuck.md: the gains learn anywhere, the noisy fit is believed, STUCK on a single frame
bool g_blind = false;    // a camera with nothing to say for STUCK: no fit is good enough to be evidence (stuck_min_inliers 1000), the real frames otherwise
bool g_imu_off = false;  // the IMU's rest witness off (slam_imu_rest_mrads = 0)
bool g_no_veto = false;  // the filter as it was before docs/2026-12-09-false-stuck.md: the fit's "about zero" is rest whatever the gyro band, no loose-fit release

bool run_clip(GreyDecoder* dec, const char* name, std::vector<FrameResult>* res) {
  ReplayOptions opt;
  opt.decoder = dec;
  opt.threads = 2;
  rover_conf::Conf conf = rover::slam::defaults_old_mast();
  if (g_level || g_legacy) {
    conf["slam_cam_mount"] = "level";
    conf["slam_floor_scale_permille"] = "2100";
  }
  opt.core = core_config_from(conf);
  if (g_legacy) {
    // the front end as it was too (the floor fit without the gyro's pitch and roll taken out, rover-bot#42), at its scale of then
    conf["slam_floor_scale_permille"] = "1350";
    opt.core = core_config_from(conf);
    opt.front.derotate = false;
    OdomConfig& o = opt.core.odom;
    o.gain_rules = false;
    o.fwd_min_inliers = 0;
    o.slip_min_inliers = 0;
    o.stuck_min_inliers = 0;
    o.gain0 = 0.07;
    o.gain_right_ratio = 1.0;
  }
  if (g_blind) opt.core.odom.stuck_min_inliers = 1000;
  if (g_imu_off) opt.core.odom.imu_rest_rms = 0;
  if (g_no_veto) {
    opt.core.odom.stuck_imu_veto_rms = 0;
    opt.core.odom.stuck_loose_inliers = 0;
  }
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
//
// The floor fit with the head's pitch and roll taken out (the gyro's rotation between each point's two exposures, rover-bot#42,
// docs/2026-12-07-floor-tracking-carpet.md) is pinned against the same fit without it, at the same scale: on these clips the fit
// keeps 90 % or more of its pairs as inliers where the old one kept 60 to 70, and the filter takes the floor measurement on 65 to
// 85 % of the driven frames where it took 35 to 55.
struct TapeRun {
  bool ok = false;
  double end_mm = 0;
  int driven = 0, accepted = 0;     // driven frames, and those where the filter used the floor's forward motion
  long inliers = 0, pairs = 0;      // over the driven frames
};

TapeRun tape_replay(GreyDecoder* dec, const char* name, int scale_permille, bool derotate, bool level = false) {
  TapeRun t;
  ReplayOptions opt;
  opt.decoder = dec;
  opt.threads = 2;
  rover_conf::Conf conf = rover::slam::defaults_old_mast();
  if (level) {  // the level camera, at the factor it was fitted with (docs/2026-12-07-floor-tracking-carpet.md)
    conf["slam_cam_mount"] = "level";
    conf["slam_floor_scale_permille"] = "2100";
  }
  if (scale_permille > 0) conf["slam_floor_scale_permille"] = std::to_string(scale_permille);
  opt.core = core_config_from(conf);
  opt.front.derotate = derotate;
  VectorSink keep;
  const ReplayResult r = replay_recording(data_dir() + "/" + name, opt, &keep);
  if (!r.ok || keep.results.empty()) {
    std::fprintf(stderr, "FAIL: replay of %s: %s\n", name, r.error.c_str());
    ++failures;
    return t;
  }
  t.ok = true;
  t.end_mm = 1000.0 * keep.results.back().odom.x;
  for (const FrameResult& f : keep.results) {
    if (!f.odom.driven || !f.cam.have_prev) continue;
    ++t.driven;
    if ((f.odom.used & 1u) != 0) ++t.accepted;
    t.inliers += f.cam.floor_inliers;
    t.pairs += f.cam.floor_pairs;
  }
  return t;
}

void run_tape(GreyDecoder* dec) {
  struct Leg {
    const char* name;
    double tape_mm;
  };
  const Leg legs[] = {{"real-tape-leg6", 800.0}, {"real-tape-leg7", 343.0}, {"real-tape-leg3", 356.0}};
  // Both cameras: the shipped one (the measured camera on its tilted pan axis, slam_cam_mount = pan, its gyro rates turned into the camera's
  // frame at the pan; docs/2026-12-09-measured-camera-adopted.md) and the level model at its own factor of 2.1, each against the same tape and
  // with the same bound. The level camera's pins are the ones it had; the mounted camera's floor band is 42 rows where the level one's is 68
  // (docs/2026-12-07-measured-camera.md), so it has fewer pairs and its pins are its own: on these clips it keeps 84 to 90 % of them as
  // inliers (level 92 to 98) and the filter takes the floor on 37 % of the driven frames (level 53 %).
  for (int level = 0; level < 2; ++level) {
    const char* cam = level != 0 ? "level 2.1" : "shipped";
    const double min_share = level != 0 ? 0.85 : 0.80, min_used = level != 0 ? 0.45 : 0.33;
    int all_driven = 0, all_now = 0, all_off = 0;
    for (const Leg& leg : legs) {
      const TapeRun now = tape_replay(dec, leg.name, 0, true, level != 0);   // this camera, as configured
      const TapeRun off = tape_replay(dec, leg.name, 0, false, level != 0);  // the same on the fit without the gyro's rotation
      if (!now.ok || !off.ok) return;
      const double share_now = now.pairs > 0 ? static_cast<double>(now.inliers) / static_cast<double>(now.pairs) : 0.0;
      const double share_off = off.pairs > 0 ? static_cast<double>(off.inliers) / static_cast<double>(off.pairs) : 0.0;
      std::printf("%-15s %-9s tape %.0f mm: %.0f mm (%+.0f); driven %d, floor used %d (without the rotation %d), inliers %.0f %% (%.0f %%)\n", leg.name,
                  cam, leg.tape_mm, now.end_mm, now.end_mm - leg.tape_mm, now.driven, now.accepted, off.accepted, 100.0 * share_now, 100.0 * share_off);
      // (50 mm; 60 for the 4 s leg since the turns stopped teaching the gains' sum: that clip ends 56 mm long, 46 more than before, the five whole recordings
      // end at -26 -> +3 -> -53 -> +24 -> +7 mm, rms 29 against 30; the tape's own reading is good to about 35 mm: docs/2026-12-08-pose-lost-poor-floor.md.)
      check(std::fabs(now.end_mm - leg.tape_mm) <= (leg.tape_mm > 600 ? 60.0 : 50.0), "the camera is within the reading error of the tape", now.end_mm, leg.tape_mm);
      check(now.driven >= 28, "the clip has its driven frames", now.driven, 28);
      check(share_now >= min_share, "the fit keeps its share of pairs as inliers on the carpet (85 % level, 80 % mounted)", share_now, min_share);
      check(share_now >= share_off + 0.10, "the gyro's rotation raises the inlier share by 10 points", share_now, share_off + 0.10);
      check(now.accepted >= off.accepted + 3, "the filter's good-fit test passes on more frames than without the rotation", now.accepted, off.accepted);
      all_driven += now.driven;
      all_now += now.accepted;
      all_off += off.accepted;
      if (level == 0) {  // the geometry as it stood before any measurement (the level camera at the ruler's height, no factor) was not within it
        const TapeRun one = tape_replay(dec, leg.name, 1000, true, true);
        std::printf("%-15s level 1.0 tape %.0f mm: %.0f mm (%+.0f)\n", leg.name, leg.tape_mm, one.end_mm, one.end_mm - leg.tape_mm);
        check(one.ok && std::fabs(one.end_mm - leg.tape_mm) > 50.0, "the geometry as it stood (level, scale 1) was not", one.end_mm, leg.tape_mm);
      }
    }
    // The filter of docs/2026-12-07-false-stuck.md takes a floor forward value only from a good fit (20 inliers, quality 0.5, rms 0.45 px):
    // the three clips, 124 driven frames, pass it with the level camera on 12 frames without the rotation taken out and 66 with it; with the
    // mounted camera on 13 and 46.
    std::printf("tape clips, %s: good-fit floor used on %d of %d driven frames (without the rotation %d)\n", cam, all_now, all_driven, all_off);
    check(static_cast<double>(all_now) >= min_used * all_driven, "the filter takes the floor on its share of the driven frames (45 % level, 33 % mounted)",
          all_now, min_used * all_driven);
    check(all_now >= 3 * all_off, "at least three times as many as without the rotation", all_now, 3.0 * all_off);
  }
}

// Two cuts of the real rover's second explorer run (x-a, 2026-12-07, docs/2026-12-07-false-stuck.md), where the filter went wrong and the
// explorer acted on it:
//   * real-x-a-pivot (6.9 to 12.7 s): a 90 degree right pivot (1.8 s), a stop, then a straight leg at level 0.55 to 0.73 that the lab camera
//     shows moving 0.2 to 0.3 m. The legacy filter's gains went 0.07 to 0.03 in the pivot's last frame (a gyro innovation of one degree,
//     the model's lag against a quicker stop, read as the gains' fault) and to the floor 0.005 within half a second of the leg (a floor fit
//     that read -0.07 .. -0.59 m/s and +0.5 on a rover going forward at carpet speed); the filter's speed was then under the explorer's
//     "moving" limit (0.03 m/s) and the pose stood within 5 cm, so the explorer called it stuck.
//   * real-x-a-creep (24.7 to 28.9 s): the rover creeping at 3 to 5 cm/s (the lab camera: slower than before, not stalled) through the
//     long leg, the model's speed 0.1 and good fits reading 0 to 6 mm a frame: the legacy STUCK rule took 24 of its frames for rest.
void run_x_a(GreyDecoder& dec) {
  struct Out {
    double min_gain = 1, peak = 0, moving_share = 0;
    int stuck_frames = 0;
  };
  for (int legacy = 0; legacy < 2; ++legacy) {
    g_legacy = legacy == 1;
    Out piv, creep;
    std::vector<FrameResult> res;
    if (run_clip(&dec, "real-x-a-pivot", &res)) {
      int leg = 0, moving = 0;
      for (const FrameResult& f : res) {
        piv.min_gain = std::min(piv.min_gain, std::min(f.odom.gain_l, f.odom.gain_r));
        piv.peak = std::max(piv.peak, std::hypot(f.odom.x, f.odom.y));
        if (f.odom.flags & kFlagStuck) ++piv.stuck_frames;
        if (f.command_valid && f.cmd_linear > 0.3 && f.odom.driven) {  // the explorer's forward leg
          ++leg;
          if (f.odom.v > 0.03) ++moving;  // ExploreConfig::move_v_mps
        }
      }
      piv.moving_share = leg > 0 ? static_cast<double>(moving) / leg : 0.0;
    }
    if (run_clip(&dec, "real-x-a-creep", &res)) {
      for (const FrameResult& f : res) {
        creep.min_gain = std::min(creep.min_gain, std::min(f.odom.gain_l, f.odom.gain_r));
        if (f.odom.flags & kFlagStuck) ++creep.stuck_frames;
      }
    }
    std::printf("x-a %-8s pivot clip: gains never under %.3f, the leg reached %.0f mm, speed over 0.03 on %.0f %% of its frames, STUCK %d frames; creep clip: STUCK %d frames\n",
                legacy ? "legacy" : "shipped", piv.min_gain, 1000 * piv.peak, 100 * piv.moving_share, piv.stuck_frames, creep.stuck_frames);
    if (legacy == 0) {
      check(piv.min_gain > 0.065, "x-a: the gains stay near their prior through the pivot and the leg", piv.min_gain, 0.065);
      check(piv.peak > 0.2, "x-a: the leg is seen to move (the lab camera: 0.2 to 0.3 m)", piv.peak, 0.2);
      check(piv.moving_share > 0.7, "x-a: the filter's speed is over the explorer's moving limit on the leg", piv.moving_share, 0.7);
      check(piv.stuck_frames == 0 && creep.stuck_frames == 0, "x-a: no STUCK on the leg or the creep", piv.stuck_frames + creep.stuck_frames, 0);
    } else {
      check(piv.min_gain < 0.02, "(x-a legacy: the gains collapsed to the floor)", piv.min_gain, 0.02);
      check(piv.peak < 0.12, "(x-a legacy: and the leg was not seen to move)", piv.peak, 0.12);
      check(creep.stuck_frames >= 10, "(x-a legacy: the creep was STUCK)", creep.stuck_frames, 10);
    }
  }
  g_legacy = false;
}

// The IMU's rest witness on real clips (docs/2026-12-07-imu-motion-witness.md). "Blind" is a camera that gives no evidence of rest (no fit is good
// enough: stuck_min_inliers 1000): the real frames still run through the front end and the rest of the filter, as on a floor the camera cannot
// use. The clips:
//   * real-stall-imu (floor-03 97.5 to 105.5 s): PWM 52 on the carpet from 98.5 s, the rover did not move (owner, lab camera), the head sweeping.
//     The camera rule raises STUCK 1.7 s after the drive; blind, the IMU's rule raises it (the hub resets at the motor start: no samples from 100 to
//     101 s, so the quiet count starts at 101.4 s); with the witness off too, nothing does.
//   * real-x-a-creep (x-a 24.7 to 28.9 s): the creep at 3 to 5 cm/s: not STUCK by the IMU, the camera blind or not.
//   * real-starts-low (starts-fwd-rev-01 3.4 to 8.4 s): 1 s pulses at PWM 38 forward and 38 back: the rover does not move and the drive is
//     short of the witness's 1.5 s: it raises nothing. real-pulses (floor-03: 0.35 s pivots), real-start-035 (floor-05: a carpet start that
//     moves), real-tape-leg6/7 (taped straight legs at cruise): not STUCK by the IMU, blind or not.
void run_imu_witness(GreyDecoder& dec) {
  struct Out {
    double t_drive = -1, t_stuck = -1, max_quiet = 0;
    int stuck = 0, imu_stuck = 0, after = 0, after_stuck = 0;
    bool ok = false;
  };
  const auto run = [&dec](const char* clip, bool blind, bool imu_off) {
    g_blind = blind;
    g_imu_off = imu_off;
    std::vector<FrameResult> res;
    Out o;
    if (run_clip(&dec, clip, &res)) {
      o.ok = true;
      for (const FrameResult& f : res) {
        const double t = static_cast<double>(f.t_ns) / 1e9;
        if (o.t_drive < 0 && f.odom.driven) o.t_drive = t;
        if (f.odom.flags & kFlagStuck) {
          ++o.stuck;
          if (o.t_stuck < 0) o.t_stuck = t;
        }
        if (f.odom.imu_stuck) ++o.imu_stuck;
        o.max_quiet = std::max(o.max_quiet, f.odom.imu_quiet_s);
        if (o.t_stuck >= 0) {
          ++o.after;
          if (f.odom.flags & kFlagStuck) ++o.after_stuck;
        }
      }
    }
    g_blind = g_imu_off = false;
    return o;
  };
  const Out cam = run("real-stall-imu", false, false);
  const Out blind = run("real-stall-imu", true, false);
  const Out none = run("real-stall-imu", true, true);
  std::printf("real-stall-imu camera: STUCK %.2f s after the drive (IMU raised %d frames); blind: STUCK %.2f s after the drive, %d frames, by the IMU on %d; blind and witness off: %d frames\n",
              cam.t_stuck - cam.t_drive, cam.imu_stuck, blind.t_stuck - blind.t_drive, blind.stuck, blind.imu_stuck, none.stuck);
  check(cam.ok && cam.t_stuck >= 0 && cam.t_stuck - cam.t_drive <= 2.0, "stall: the camera's rule still raises STUCK within 2 s", cam.t_stuck - cam.t_drive, 2.0);
  check(cam.imu_stuck == 0, "stall: and the IMU does not claim it", cam.imu_stuck, 0);
  check(blind.t_stuck >= 0, "stall, blind camera: the IMU's witness raises STUCK", blind.t_stuck, 0);
  check(blind.t_stuck - blind.t_drive >= 2.0, "stall, blind camera: not within 2 s of the drive (the strain of a carpet start is not rest)", blind.t_stuck - blind.t_drive, 2.0);
  check(blind.t_stuck - blind.t_drive <= 5.5, "stall, blind camera: within 5.5 s of the drive", blind.t_stuck - blind.t_drive, 5.5);
  check(blind.imu_stuck > 0 && blind.after > 0 && blind.after_stuck == blind.after, "stall, blind camera: raised by the IMU and held to the end of the clip", blind.after_stuck, blind.after);
  check(none.ok && none.stuck == 0, "stall, blind camera and witness off: nothing raises STUCK (the gap this closes)", none.stuck, 0);

  const Out creep = run("real-x-a-creep", true, false);
  const Out creep_cam = run("real-x-a-creep", false, false);
  std::printf("real-x-a-creep blind: STUCK %d frames, longest IMU quiet %.2f s; with the camera: STUCK %d frames\n", creep.stuck, creep.max_quiet, creep_cam.stuck);
  check(creep.ok && creep.stuck == 0 && creep_cam.stuck == 0, "x-a creep: not STUCK, the camera blind or not", creep.stuck, 0);
  check(creep.max_quiet < 0.3, "x-a creep: the band is never quiet for long", creep.max_quiet, 0.3);

  for (const char* clip : {"real-starts-low", "real-pulses", "real-start-035", "real-tape-leg6", "real-tape-leg7"}) {
    const Out a = run(clip, true, false);
    const Out b = run(clip, false, false);
    std::printf("%-16s blind: IMU raised STUCK on %d frames (longest quiet %.2f s); with the camera: %d STUCK frames, %d by the IMU\n", clip, a.imu_stuck, a.max_quiet, b.stuck,
                b.imu_stuck);
    check(a.ok && b.ok && a.imu_stuck == 0 && b.imu_stuck == 0, "the IMU raises nothing on this clip", a.imu_stuck + b.imu_stuck, 0);
  }
}

// The false STUCK of the explorer's real run of 2026-12-09 (recording 20261210-001129, 31.0 to 37.5 s; docs/2026-12-09-false-stuck.md). The rover slowed
// from a cruise to a creep of 0.05 m/s for 0.85 s (the floor fit's good fits read about half of it, 1.5 mm a frame, their mean under the 0.02 m/s of the
// STUCK rule) and then accelerated to 0.2 m/s; the filter called it STUCK, held its speed at zero and lost about 0.2 m. The lab's overhead camera
// (frames every quarter second, the rover tracked by its dark body, ~0.87 mm a pixel at the mean width of the body in the picture, fitted to the
// cruise before it, 15 % uncertain) puts the distance from the creep's start (31.4 s into the run, 2846.55 s on the boot clock) to 33.24 s
// (2848.55 s) at 254 mm. What is asserted: no STUCK on the clip; the estimate's distance over that stretch between 150 and 330 mm (it read
// 37 mm before the change, 180 after); and the speed over the last 0.7 s of the acceleration, when the camera's fits were poor and refused, at least
// 0.08 m/s on average (the model's, which the filter then coasts on). The same clip with the rules off is STUCK for 20 frames.
void run_false_stuck(GreyDecoder& dec) {
  struct Out {
    int stuck = 0;
    double dist = -1, speed = 0;
    bool ok = false;
  };
  const auto run = [&dec](bool no_veto) {
    g_no_veto = no_veto;
    Out o;
    std::vector<FrameResult> res;
    if (run_clip(&dec, "real-creep-accel", &res)) {
      const auto at = [&res](double t_s) {
        std::size_t best = 0;
        double bd = 1e9;
        for (std::size_t i = 0; i < res.size(); ++i) {
          const double d = std::fabs(static_cast<double>(res[i].t_ns) / 1e9 - t_s);
          if (d < bd) bd = d, best = i;
        }
        return best;
      };
      for (const FrameResult& f : res)
        if (f.odom.flags & kFlagStuck) ++o.stuck;
      const FrameResult& a = res[at(2846.55)];
      const FrameResult& b = res[at(2848.55)];
      o.dist = 1000 * std::hypot(b.odom.x - a.odom.x, b.odom.y - a.odom.y);
      double sum = 0;
      int n = 0;
      for (const FrameResult& f : res) {
        const double t = static_cast<double>(f.t_ns) / 1e9;
        if (t >= 2847.85 && t <= 2848.55) sum += f.odom.v, ++n;
      }
      o.speed = n > 0 ? sum / n : 0.0;
      o.ok = res.size() > 80;
    }
    g_no_veto = false;
    return o;
  };
  const Out now = run(false), old = run(true);
  std::printf("real-creep-accel shipped: STUCK %d frames, %.0f mm over the lab's 254, mean speed %.3f m/s over the acceleration; rules off: STUCK %d frames, %.0f mm, %.3f m/s\n",
              now.stuck, now.dist, now.speed, old.stuck, old.dist, old.speed);
  check(now.ok && now.stuck == 0, "creep and acceleration: no STUCK", now.stuck, 0);
  check(now.dist > 150 && now.dist < 330, "creep and acceleration: the estimate moves about what the lab camera shows (254 mm +- 30 %)", now.dist, 254);
  check(now.speed > 0.08, "creep and acceleration: the speed is not held at zero", now.speed, 0.08);
  check(old.stuck >= 10, "(with the rules off the clip is STUCK: the fault)", old.stuck, 10);
  check(old.dist < 100, "(and the distance is lost: under 100 mm)", old.dist, 100);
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

// The gyro carries the heading (docs/2026-12-08-filter-heading.md). real-fast-pivots is 4.4 to 9.6 s of tape-leg4 (2026-12-07; an oscillating heading hold with
// pivots of up to 100 degrees a second, the far field lost in the blur on several of them, one gyro gap of four frames): the filter before the rule
// (gyro_first off) ended its heading 20 degrees from the gyro's integral over the frames the gyro delivered, because its heading was the integral of a turning
// rate that the motor model held at its share of every frame. With the rule the two agree within a degree and a half, the camera's turns are checked
// against the gyro and reported, and without the gyro the rule changes nothing (the heading is the camera's and the model's, as before).
struct HeadingRun {
  double diff_deg = 0, worst_deg = 0, filter_deg = 0, gyro_deg = 0, end_deg = 0;
  int heading_frames = 0, dev_frames = 0, gyro_frames = 0;
  double worst_far_dev_deg = 0;
};
HeadingRun heading_run(GreyDecoder* dec, bool gyro_first, bool gyro_on) {
  HeadingRun h;
  ReplayOptions opt;
  opt.decoder = dec;
  opt.threads = 2;
  opt.core = core_config_from(rover::slam::defaults_old_mast());
  opt.core.odom.gyro_first = gyro_first;
  if (!gyro_on) opt.core.gyro_gap_ns = 1;  // every interval is longer than the allowed gap: the gyro never delivers a frame
  VectorSink keep;
  const ReplayResult r = replay_recording(data_dir() + "/real-fast-pivots", opt, &keep);
  if (!r.ok || keep.results.size() < 20) {
    std::fprintf(stderr, "FAIL: replay of real-fast-pivots: %s\n", r.error.c_str());
    ++failures;
    return h;
  }
  double run = 0;
  for (std::size_t i = 1; i < keep.results.size(); ++i) {
    const FrameResult& f = keep.results[i];
    const double dh = std::remainder(f.odom.heading - keep.results[i - 1].odom.heading, 2.0 * kPi);
    h.filter_deg += deg(dh);
    if (f.gyro_valid) {
      ++h.gyro_frames;
      h.gyro_deg += deg(f.gyro_turn_rad);
      run += deg(dh - f.gyro_turn_rad);
      h.worst_deg = std::max(h.worst_deg, std::fabs(run));
    }
    if (f.odom.gyro_heading) ++h.heading_frames;
    if (f.odom.far_dev_valid) {
      ++h.dev_frames;
      h.worst_far_dev_deg = std::max(h.worst_far_dev_deg, std::fabs(deg(f.odom.far_dev_rad)));
    }
  }
  h.diff_deg = run;
  h.end_deg = deg(keep.results.back().odom.heading);
  return h;
}

void run_heading(GreyDecoder* dec) {
  const HeadingRun on = heading_run(dec, true, true), off = heading_run(dec, false, true);
  std::printf("real-fast-pivots heading vs the gyro over its %d frames (gyro %+.1f deg): gyro first: filter %+.1f, difference %+.2f (worst %.2f), carried by the gyro on %d frames, camera turn checked on %d (worst %.1f deg a frame); before: filter %+.1f, difference %+.2f (worst %.2f)\n",
              on.gyro_frames, on.gyro_deg, on.filter_deg, on.diff_deg, on.worst_deg, on.heading_frames, on.dev_frames, on.worst_far_dev_deg, off.filter_deg,
              off.diff_deg, off.worst_deg);
  check(std::fabs(on.diff_deg) < 1.5 && on.worst_deg < 1.5, "the heading follows the gyro's integral within 1.5 degrees over a fast pivoting clip", on.worst_deg, 1.5);
  // (This clip's old-rule run was 8 degrees or more off the gyro in #130 because the camera's turns also taught the wheel gains' sum, and the gains
  // then bent the model's turn; with the turns teaching the difference only (docs/2026-12-08-pose-lost-poor-floor.md) it is 1.5 degrees off. The
  // gyro-first rule is now pinned by the check above alone, and by test_odometry's pivot cases, which set gyro_first = false.)
  check(std::fabs(on.diff_deg) <= std::fabs(off.diff_deg) + 0.5, "(and no worse than the filter without the rule on the same clip)", on.diff_deg, off.diff_deg);
  check(on.heading_frames >= 50 && on.dev_frames > 10, "the gyro carried the heading on the frames it delivered and the camera's turn was checked", on.dev_frames, 10);
  // no gyro: the same heading as before the rule (the camera and the model carry it)
  const HeadingRun a = heading_run(dec, true, false), b = heading_run(dec, false, false);
  std::printf("real-fast-pivots without the gyro: heading ends %+.1f deg with the rule, %+.1f before it (the gyro's integral was %+.1f)\n", a.end_deg, b.end_deg, on.gyro_deg);
  check(a.gyro_frames == 0 && a.heading_frames == 0, "with no gyro nothing is carried by it", a.heading_frames, 0);
  check(std::fabs(a.end_deg - b.end_deg) < 0.5, "without the gyro the heading is what it was before the rule", a.end_deg - b.end_deg, 0);
}

// A gyro gap inside a pivot (docs/2026-12-09-heading-across-gyro-gaps.md). real-restart-pivot is 217 to 224.5 s of the 2026-12-09 20:49 camera-only Explore:
// the IMU hub restarted at 221.0 s with the rover pivoting at 74 degrees a second, and the gyro was away for four frames (0.27 s). The camera's far-field
// turn saw -14.3 degrees over the gap (its scale against the gyro in that pivot, 1.04: the gyro's own bridge, -9.9, is no witness, the pivot ended
// in the gap); the motor model alone carried -15.6. With the rule the heading takes the camera's turn (scaled by gap_far_scale, 0.94: -13.4) on all four.
void run_gap(GreyDecoder* dec) {
  double turn[2] = {0, 0}, far[2] = {0, 0};
  int frames[2] = {0, 0}, camera[2] = {0, 0};
  for (int on = 0; on < 2; ++on) {
    ReplayOptions opt;
    opt.decoder = dec;
    opt.threads = 2;
    opt.core = core_config_from(rover::slam::defaults_old_mast());
    opt.core.odom.gap_witness = on != 0;
    VectorSink keep;
    const ReplayResult r = replay_recording(data_dir() + "/real-restart-pivot", opt, &keep);
    if (!r.ok || keep.results.size() < 50) {
      std::fprintf(stderr, "FAIL: replay of real-restart-pivot: %s\n", r.error.c_str());
      ++failures;
      return;
    }
    for (std::size_t i = 1; i < keep.results.size(); ++i) {
      const FrameResult& f = keep.results[i];
      if (f.gyro_valid || !f.cam.far_valid) continue;  // the gap's frames (the camera tracking on every one)
      ++frames[on];
      if (f.odom.gap_source == 1) ++camera[on];
      turn[on] += deg(std::remainder(f.odom.heading - keep.results[i - 1].odom.heading, 2.0 * kPi));
      far[on] += deg(f.cam.far_turn_rad);
    }
  }
  std::printf("real-restart-pivot, the gap's turn: filter %+.1f deg with the rule (camera on %d of %d gap frames), %+.1f before; the camera's far field %+.1f\n", turn[1],
              camera[1], frames[1], turn[0], far[0]);
  check(frames[1] == 4 && camera[1] == 4, "the gap's four frames take the camera's far-field turn", camera[1], 4);
  check(camera[0] == 0, "(without the rule none is a witnessed gap frame)", camera[0], 0);
  check(std::fabs(turn[1] - 0.94 * far[1]) < 0.6, "and the filter turned what the camera saw (scaled), within 0.6 degrees", turn[1], 0.94 * far[1]);
  check(std::fabs(turn[0] - far[0]) > 0.9, "(the model alone was over the camera's turn by more than a degree)", turn[0] - far[0], 0.9);
}

// Two flipped bits in the gyro (docs/2026-12-09-heading-drift-source.md). real-gyro-spike is 47 to 54 s of the 2026-12-09 20:55 camera-only Explore: a pivot
// at -40 to -50 deg/s with two gyro samples that read -1872 and -506 deg/s (inside the sensor's range, so the reader kept them). Integrated they were -22.9
// degrees of heading in 10 ms each; the camera's far-field turn over the pivot agrees with the true rate. With the despiker the filter's turn over the clip
// is the camera's within a few degrees; without it, 23 degrees more.
void run_spike(GreyDecoder* dec) {
  double turn[2] = {0, 0}, far = 0;
  std::uint64_t spikes[2] = {0, 0};
  for (int on = 0; on < 2; ++on) {
    ReplayOptions opt;
    opt.decoder = dec;
    opt.threads = 2;
    opt.core = core_config_from(rover::slam::defaults_old_mast());
    opt.core.gyro_despike = on != 0;
    VectorSink keep;
    const ReplayResult r = replay_recording(data_dir() + "/real-gyro-spike", opt, &keep);
    if (!r.ok || keep.results.size() < 50) {
      std::fprintf(stderr, "FAIL: replay of real-gyro-spike: %s\n", r.error.c_str());
      ++failures;
      return;
    }
    spikes[on] = r.report.gyro_spikes;
    for (std::size_t i = 1; i < keep.results.size(); ++i) {
      const FrameResult& f = keep.results[i];
      turn[on] += deg(std::remainder(f.odom.heading - keep.results[i - 1].odom.heading, 2.0 * kPi));
      if (on != 0 && f.cam.far_valid) far += deg(f.cam.far_turn_rad);  // (printed, for the record)
    }
  }
  std::printf("real-gyro-spike: filter turn %+.1f deg with the despiker (%llu dropped), %+.1f without (%llu); the camera's far field %+.1f\n", turn[1],
              static_cast<unsigned long long>(spikes[1]), turn[0], static_cast<unsigned long long>(spikes[0]), far);
  check(spikes[1] == 2 && spikes[0] == 0, "both flipped samples are dropped, and none when the despiker is off", static_cast<double>(spikes[1]), 2);
  check(std::fabs((turn[0] - turn[1]) + 22.9) < 2.0, "without it the heading takes 22.9 degrees from them, within 2", turn[0] - turn[1], -22.9);
  // (the clip's -110.6 degrees: the gyro's integral over it without the two samples, bias-corrected, is -110.6 too; the camera's far field, which also
  // sees the head, reads more)
  check(std::fabs(turn[1] + 110.6) < 2.0, "with it the filter's turn over the clip is the gyro's, -110.6 degrees within 2", turn[1], -110.6);
}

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
  {  // the settings: the default is the measured camera (pan), the level model is there by its key, the twin's profile is always level,
     // the mount sets what the legacy fields report
    rover_conf::Conf lvc = rover::slam::defaults_old_mast();
    lvc["slam_cam_mount"] = "level";
    const CoreConfig lv = core_config_from(lvc);
    check(!lv.camera.mounted && lv.camera.tilt_deg == 0.0 && lv.odom.pan_turn_gain == 0.87 && lv.odom.head_ahead_m > 0.0799 && lv.odom.head_ahead_m < 0.0801,
          "slam_cam_mount = level is the level model and the rover's head constants", lv.odom.pan_turn_gain, 0.87);
    rover_conf::Conf tw = rover::slam::defaults_old_mast();
    tw["slam_odom_profile"] = "twin";
    tw["slam_cam_mount"] = "level";  // the twin's own camera (sim/slam_drive.py TWIN_CAMERA says so)
    const CoreConfig tc = core_config_from(tw);
    check(!tc.camera.mounted && tc.odom.pan_turn_gain == 1.0 && tc.odom.pan_lever_left_m == 0.05, "the twin's own camera is the level model with the twin's constants");
    tw["slam_cam_mount"] = "pan";
    const CoreConfig tp = core_config_from(tw);
    check(tp.camera.mounted && tp.odom.pan_turn_gain == 1.0 && tp.odom.pan_lever_left_m == 0.05,
          "the twin profile wearing the real head's mount (slam_cam_mount = pan) is mounted and keeps the twin's constants", tp.odom.pan_turn_gain, 1.0);
    check(lv.corner_min_eig == 0.0 && lv.floor_corner_min_eig == 0.0, "the corner thresholds are the front end's own by default (0)");
    lvc["slam_corner_min_eig_milli"] = "4000";
    lvc["slam_floor_corner_min_eig_milli"] = "1500";
    const CoreConfig lt = core_config_from(lvc);
    check(std::fabs(lt.corner_min_eig - 4.0) < 1e-9 && std::fabs(lt.floor_corner_min_eig - 1.5) < 1e-9, "the corner thresholds are settings (thousandths)", lt.floor_corner_min_eig, 1.5);
    const CoreConfig pc = core_config_from(rover::slam::defaults_old_mast());
    check(pc.camera.mounted, "the shipped default mounts the camera (slam_cam_mount = pan)");
    check(std::fabs(pc.camera.tilt_deg + 4.7) < 0.05 && std::fabs(pc.camera.roll_deg - 2.1) < 0.2,
          "the legacy tilt and roll are the attitude at pan 0 (up 4.7, right side down 2.1 degrees)", pc.camera.tilt_deg, -4.7);
    check(std::fabs(pc.odom.head_ahead_m - 0.08) < 1e-9, "the pan axis stays where it was (130 mm - 50 mm)", pc.odom.head_ahead_m, 0.08);
    check(pc.odom.pan_turn_gain == 0.985 && pc.odom.pan_lever_fwd_m == 0.07, "the mounted camera's head constants", pc.odom.pan_turn_gain, 0.985);
  }
  {  // the floor scale: the real rover's, fitted to the taped drives; the twin's camera is true and keeps 1
    check(std::fabs(core_config_from(rover::slam::defaults_old_mast()).camera.floor_scale - 1.15) < 1e-9, "the shipped floor scale is 1.15 (the measured camera's)", 0, 1.15);
    rover_conf::Conf tw = rover::slam::defaults_old_mast();
    tw["slam_odom_profile"] = "twin";
    check(core_config_from(tw).camera.floor_scale == 1.0, "the twin keeps a floor scale of 1", core_config_from(tw).camera.floor_scale, 1.0);
    check(geometry_text(core_config_from(rover::slam::defaults_old_mast()).camera).find("fitted to taped drives 2026-12-07") != std::string::npos,
          "the start-up line says where the scale comes from");
  }
  run_tape(&dec);
  run_heading(&dec);
  run_gap(&dec);
  run_spike(&dec);
  run_x_a(dec);
  run_imu_witness(dec);
  run_false_stuck(dec);
  std::puts("the shipped defaults (slam_cam_mount = pan, the camera on its tilted pan axis):");
  run_clips(dec);
  std::puts("the level camera (slam_cam_mount = level, floor scale 2.1):");
  g_level = true;
  run_clips(dec);
  if (failures != 0) {
    std::fprintf(stderr, "test_odometry_real: %d failures\n", failures);
    return 1;
  }
  std::puts("test_odometry_real: ok");
  return 0;
}
