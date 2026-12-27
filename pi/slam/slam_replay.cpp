// slam-replay: runs roverslam's library over a recording, the way roverslam feeds it live, and writes
// what it says about every frame (docs/slam.md "Building it without the rover", rover-bot#38). It
// reads; it never writes into the recording.
//
//   slam-replay DIR [--csv FILE] [--summary FILE] [--conf FILE] [--threads N] [--time]
//                   [--from S] [--to S] [--decoder tj|libjpeg] [--map OUT [--truth FILE [--true-pose] [--world FILE]]]
//
// The JPEG decode is libturbojpeg's where turbojpeg.h was there to build with (the Pi's cross-build),
// and libjpeg's own API (jpeglib.h, the same libjpeg-turbo code) where only that exists (the lab
// server): the same half-size grey image either way. Two runs give byte-identical files; --time adds
// the stage times, which are the machine's and differ from run to run.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "map_feed.hpp"
#include "replay.hpp"
#include "floor_dump.hpp"
#include "floor_probe.hpp"
#include "floor_range_study.hpp"
#include "floor_replay.hpp"
#include "floor_seam_log.hpp"
#include "mount_geometry.hpp"
#include "seam_dump.hpp"
#include "station_feed.hpp"
#include "keyframe_probe.hpp"  // (after map_feed.hpp: map_score.hpp declares its own kPi, which must come before camera_model.hpp's)
#include "orb_describer.hpp"
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
#include "tj_decoder.hpp"
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
#include "jpeg_decoder.hpp"
#endif

namespace {

const char* const kUsage =
    "usage: slam-replay DIR [--csv FILE] [--odom FILE] [--summary FILE] [--conf FILE] [--threads N] [--time]\n"
    "                       [--from S] [--to S] [--decoder tj|libjpeg]\n"
    "Runs the roverslam library over the recording DIR and writes, for every frame, what the front end\n"
    "found (--csv; '-' is stdout), what the odometry filter made of it (--odom; columns in\n"
    "pi/slam/odom_csv.hpp) and a summary (--summary, default stdout).\n"
    "  --conf FILE     settings in the format of /etc/rover.conf (default: ROVER_CONF, else /etc/rover.conf)\n"
    "  --threads N     OpenCV's threads (default slam_cv_threads, 2); the results do not depend on it\n"
    "  --no-despike    keep the gyro samples that jump by more than a body can (the filter before 2026-12-09; gyro_despike.hpp)\n"
    "  --no-imu        drop the recording's IMU samples and restarts: the library runs in the declared no-gyro mode (rover-bot#240)\n"
    "  --gyro-cut FILE cut holes into the recording's IMU: a line a hole, \"FROM TO\" in boot ns, in order (rover-bot#226, tools/gyro_gap_study.py)\n"
    "  --time          add the stage times (microseconds) to the CSV and the cost to the summary\n"
    "  --from S --to S replay only this part, seconds from the recording's first item\n"
    "                  (the camera's mount is the recording's own, ROVER_MOUNT=conf: the settings'. The floor scale is the recording's own when it was\n"
    "                  simulated or has a truth, else the settings'; ROVER_FLOOR_SCALE=recording or =settings forces either, --set comes over both)\n"
    "  --set KEY=VALUE a setting of /etc/rover.conf for this run (e.g. slam_pan_lag_ms=40, slam_gyro_sign=-1); may repeat\n"
    "  --param K=V     a front-end parameter (FrontEndParams in front_end.hpp: corner_min_eig, fb_px, still_px,\n"
    "                  ransac_tol_px, min_kept, floor_gap_px, far_gap_px, the cell sizes, lk_levels, lk_window); may repeat\n"
    "  --odom-param K=V an odometry filter setting for this run (OdomConfig: far_sigma, far_turn_rel, far_parallax_per_m, floor_turn_sigma,\n"
    "                  floor_turn_rel, gyro_sigma, gyro_scale_sigma, bias_sigma0, q_bias, q_w, w_step_rel, floor_left_sigma, track_m, gain_sigma_max, uncertain_pos_sigma_m,\n"
    "                  lost_pos_sigma_m, the floor's forward measurement floor_fwd_sigma, floor_rel_sigma, floor_rel_sigma_uncalibrated,\n"
    "                  fwd_min_quality, fwd_max_rms_px, fwd_max_turn_rad, fwd_min_inliers, fwd_strong_inliers, stuck_min_inliers, the prior gain0 and its sd gain_sigma0,\n"
    "                  and the switches gyro_first, gyro_first_fuse, gain_turn_diff_only, gap_witness, fwd_after_left_refusal, drive_scale as 0 or 1;\n"
    "                  the drive's own camera speed, drive_scale.hpp: ds_min_inliers, ds_min_quality, ds_max_rms_px, ds_ring, ds_min_frames, ds_hampel, ds_max_rel_se,\n"
    "                  ds_sigma_rel, ds_min_speed, ds_idle_s; the stall window that holds the gains: gain_stall_share (0: off), gain_stall_window_s,\n"
    "                  gain_stall_min_m, gain_stall_frames, and the switches gain_fwd_judged, gain_low_judged and sonar_gains as 0 or 1;\n"
    "                  SLIP's expiry slip_stale_s);\n"
    "                  may repeat\n"
    "  --stall FILE    the stall window, a row a frame: whether it held the gains, whether the frame could have taught them but for it, its frames, and\n"
    "                  the motor model's and the measurements' travel over them (docs/2026-12-22-stall-window-real.md)\n"
    "  --decoder NAME  tj (libturbojpeg) or libjpeg, whichever this build has (default: tj, else libjpeg)\n"
    "  --map OUT       make the sonar map (pi/slam/mapper.hpp) at the filter's pose and write it to the directory OUT:\n"
    "                  tiles/ (one file per tile, see map_files.hpp), map.txt, map.png and path.png (one pixel a cell),\n"
    "                  and the mapper's counts in the summary\n"
    "  --map-param K=V a mapper setting (mapper.hpp MapConfig: pan_lag_ms, pose_offset_ms, axis_offset_deg, sonar_ahead_m,\n"
    "                  hit_rate_max_dps, free_rate_max_dps, sigma0_m, sigma1_m, rel_window_s, jump_m, no_echo_m,\n"
    "                  clear_reach_m, shadow_scale, free_trust_m, far_floor, clamp_lo, clamp_hi, layers, layerN_half, layerN_free, layerN_hit for N 0..4, run_one_edge_scale, run_step_m,\n"
    "                  run_min_width_deg, run_max_width_deg); may repeat\n"
    "  --floor         with --map: the camera's floor as well (pi/slam/floor_layer.hpp): learned from the frames, followed up the image, put in\n"
    "                  the map beside the sonar's; the published map is the fusion, the sonar's own and the camera's are written to OUT/sonar and\n"
    "                  OUT/camera\n"
    "  --camera-only   with --map: the camera is the only range sensor, as roverslam runs it on the rover (slam_range_sensor = none): --floor with the\n"
    "                  service's settings (declared start, exposure compensation, 10 frames a second, the far floor held) and the State's range ignored;\n"
    "                  --floor-param comes over them\n"
    "  --no-range      the filter ignores the State's range, as roverslam does with slam_range_sensor = none (without --camera-only's floor and map)\n"
    "  --floor-overlay DIR  with --floor: a picture (the frame with each band's followed floor and foot drawn) of every --floor-every N-th (default 1)\n"
    "                  frame the camera layer dealt with, and DIR/floor.log with what became of every one\n"
    "  --range-csv FILE  with --floor: what the camera's floor says as distances, per frame and band, for the level and for the set camera\n"
    "                  (pi/slam/floor_range_study.hpp; tools/range_study.py reads it)\n"
    "  --floor-param K=V  a camera-layer setting (floor_replay.hpp set_floor_param); may repeat\n"
    "  --floor-probe FILE S0 S1  with --floor: for every frame the layer dealt with between S0 and S1 seconds from the first frame, write the\n"
    "                  floor model's prototypes and its verdict on the cells of the nearest rows (pi/slam/floor_probe.hpp; tools/floor_model_probe.py)\n"
    "  --floor-dump FILE N  with --floor: a binary record of every N-th frame the layer dealt with (cells, model, pose, ground points; pi/slam/floor_dump.hpp;\n"
    "                  tools/floor_set_build.py reads it)\n"
    "  --seam-dump FILE  with --floor: every followed frame's cells, columns, model and pose in one binary file (pi/slam/seam_dump.hpp;\n"
    "                  tools/seam_study.py reads it)\n"
    "  --seam-log FILE  with --floor and --floor-param seam=1: what the seam classifier said of every followed frame, as a CSV\n"
    "                  (pi/slam/floor_seam_log.hpp; tools/seam_study.py, tools/probe_study.py read it)\n"
    "  --stations     find the stations (pi/slam/station.hpp: a stop with a wide sweep of the head) and list them in the summary\n"
    "  --keyframes     with --stations: choose the keyframes of each station as roverslam would, decode them full size, find their ORB features\n"
    "                  and print their sizes and this machine's costs (nothing is written)\n"
    "  --station-param K=V   a station-rule setting (rest_v, rest_w, rest_s, still_radius_m, still_heading_rad, sweep_span_deg,\n"
    "                  min_readings, settle_s, settle_deg, max_wait_s, new_station_m, new_station_rad); may repeat\n"
    "  --truth FILE    a twin's truth.csv (sim/slam_drive.py): the frames' true poses, for --true-pose and --world\n"
    "  --true-pose     with --truth: feed the mapper the true pose in place of the filter's (the map's own error alone)\n"
    "  --world FILE    with --truth: score the map against the twin's world (sim/world_walls.py writes FILE)\n";

bool to_double(const char* s, double* out) {
  char* end = nullptr;
  *out = std::strtod(s, &end);
  return end != s && *end == '\0' && *out >= 0;
}

// "name=value" for one of the odometry filter's settings (rover::slam::OdomConfig, the ones that decide the heading: sigmas, the bias, the
// gyro-first rule); false when the name or the value is not one. May be negative or zero (to_double refuses negatives).
bool set_odom_param(rover::slam::OdomConfig* c, const std::string& kv) {
  const std::size_t eq = kv.find('=');
  if (eq == std::string::npos) return false;
  const std::string k = kv.substr(0, eq);
  char* end = nullptr;
  const double d = std::strtod(kv.c_str() + eq + 1, &end);
  if (end == kv.c_str() + eq + 1 || *end != '\0') return false;
  struct Entry {
    const char* name;
    double* p;
  };
  const Entry table[] = {
      {"far_sigma", &c->far_sigma},
      {"far_turn_rel", &c->far_turn_rel},
      {"far_parallax_per_m", &c->far_parallax_per_m},
      {"floor_turn_sigma", &c->floor_turn_sigma},
      {"floor_turn_rel", &c->floor_turn_rel},
      {"gyro_sigma", &c->gyro_sigma},
      {"gap_max_s", &c->gap_max_s},
      {"gap_far_scale", &c->gap_far_scale},
      {"nogyro_far_scale", &c->nogyro_far_scale},
      {"nogyro_blind_rel", &c->nogyro_blind_rel},
      {"nogyro_floor_scale", &c->nogyro_floor_scale},
      {"gap_rate_hold_s", &c->gap_rate_hold_s},
      {"gyro_scale_sigma", &c->gyro_scale_sigma},
      {"bias_sigma0", &c->bias_sigma0},
      {"q_bias", &c->q_bias},
      {"q_w", &c->q_w},
      {"w_step_rel", &c->w_step_rel},
      {"floor_left_sigma", &c->floor_left_sigma},
      {"track_m", &c->track_m},
      {"gain_sigma_max", &c->gain_sigma_max},
      {"uncertain_pos_sigma_m", &c->uncertain_pos_sigma_m},
      {"lost_pos_sigma_m", &c->lost_pos_sigma_m},
      // the floor's forward measurement (rover-bot#39: the measured camera's re-tune)
      {"floor_fwd_sigma", &c->floor_fwd_sigma},
      {"floor_rel_sigma", &c->floor_rel_sigma},
      {"floor_rel_sigma_uncalibrated", &c->floor_rel_sigma_uncalibrated},
      {"fwd_min_quality", &c->fwd_min_quality},
      {"fwd_max_rms_px", &c->fwd_max_rms_px},
      {"fwd_max_turn_rad", &c->fwd_max_turn_rad},
      {"gain0", &c->gain0},
      {"gain_sigma0", &c->gain_sigma0},
      {"ds_min_quality", &c->drive_scale.min_quality},
      {"ds_max_rms_px", &c->drive_scale.max_rms_px},
      {"ds_hampel", &c->drive_scale.hampel},
      {"ds_max_rel_se", &c->drive_scale.max_rel_se},
      {"ds_sigma_rel", &c->drive_scale.sigma_rel},
      {"ds_min_speed", &c->drive_scale.min_speed},
      {"ds_idle_s", &c->drive_scale.idle_s},
      {"imu_rest_lock_s", &c->imu_rest_lock_s},
      {"rest_lock_s", &c->rest_lock_s},
      {"gain_stall_share", &c->gain_stall_share},
      {"gain_stall_window_s", &c->gain_stall_window_s},
      {"gain_stall_min_m", &c->gain_stall_min_m},
      {"slip_stale_s", &c->slip_stale_s},
  };
  if (k == "fwd_min_inliers" || k == "fwd_strong_inliers" || k == "stuck_min_inliers") {
    (k == "fwd_min_inliers" ? c->fwd_min_inliers : k == "fwd_strong_inliers" ? c->fwd_strong_inliers : c->stuck_min_inliers) = static_cast<int>(d);
    return true;
  }
  if (k == "ds_min_inliers" || k == "ds_ring" || k == "ds_min_frames") {
    (k == "ds_min_inliers" ? c->drive_scale.min_inliers : k == "ds_ring" ? c->drive_scale.ring : c->drive_scale.min_frames) = static_cast<int>(d);
    return true;
  }
  if (k == "drive_scale") {
    c->drive_scale.enabled = d != 0.0;
    return true;
  }
  if (k == "gain_stall_frames") {
    c->gain_stall_frames = static_cast<int>(d);
    return true;
  }
  if (k == "stuck_agree_frames") {
    c->stuck_agree_frames = static_cast<int>(d);
    return true;
  }
  if (k == "fwd_after_left_refusal") {
    c->fwd_after_left_refusal = d != 0.0;
    return true;
  }
  if (k == "gain_fwd_judged" || k == "gain_low_judged" || k == "sonar_gains") {
    (k == "gain_fwd_judged" ? c->gain_fwd_judged : k == "gain_low_judged" ? c->gain_low_judged : c->sonar_gains) = d != 0.0;
    return true;
  }
  if (k == "gyro_first" || k == "gyro_first_fuse" || k == "gain_turn_diff_only" || k == "gap_witness" || k == "nogyro_far_primary") {
    (k == "gyro_first" ? c->gyro_first : k == "gyro_first_fuse" ? c->gyro_first_fuse : k == "gap_witness" ? c->gap_witness
     : k == "nogyro_far_primary" ? c->nogyro_far_primary : c->gain_turn_diff_only) = d != 0.0;
    return true;
  }
  for (const Entry& e : table)
    if (k == e.name) {
      *e.p = d;
      return true;
    }
  return false;
}

// "name=value" for one of the front end's parameters (rover::slam::FrontEndParams); false when the name
// or the value is not one.
bool set_param(rover::slam::FrontEndParams* p, const std::string& kv) {
  const std::size_t eq = kv.find('=');
  if (eq == std::string::npos) return false;
  const std::string k = kv.substr(0, eq);
  double d = 0;
  if (k == "shutter_t0_ms" || k == "roll_sign" || k == "pitch_scale") {  // these may be negative
    char* end = nullptr;
    d = std::strtod(kv.c_str() + eq + 1, &end);
    if (end == kv.c_str() + eq + 1 || *end != '\0') return false;
    (k == "shutter_t0_ms" ? p->shutter_t0_ms : k == "roll_sign" ? p->roll_sign : p->pitch_scale) = d;
    return true;
  }
  if (!to_double(kv.c_str() + eq + 1, &d)) return false;
  const int i = static_cast<int>(d);
  if (k == "derotate") p->derotate = i != 0;
  else if (k == "readout_ms") p->readout_ms = d;
  else if (k == "shutter_search_ms") p->shutter_search_ms = d;
  else if (k == "shutter_search_step_ms") p->shutter_search_step_ms = d;
  else if (k == "far_check_px") p->far_check_px = d;
  else if (k == "far_pitch_parallax") p->far_pitch_parallax = i != 0;
  else if (k == "corner_min_eig") p->corner_min_eig = d;
  else if (k == "fb_px") p->fb_px = d;
  else if (k == "still_px") p->still_px = d;
  else if (k == "ransac_tol_px") p->ransac_tol_px = d;
  else if (k == "floor_max_range_m") p->floor_max_range_m = d;
  else if (k == "min_kept") p->min_kept = i;
  else if (k == "floor_gap_px") p->floor_gap_px = i;
  else if (k == "floor_gap_mounted_px") p->floor_gap_mounted_px = i;
  else if (k == "floor_corner_min_eig_mounted") p->floor_corner_min_eig_mounted = d;
  else if (k == "floor_corner_min_eig") p->floor_corner_min_eig = d;
  else if (k == "bottom_margin_px") p->bottom_margin_px = i;
  else if (k == "far_gap_px") p->far_gap_px = i;
  else if (k == "floor_cell_w") p->floor_cell_w = i;
  else if (k == "floor_cell_h") p->floor_cell_h = i;
  else if (k == "far_cell_w") p->far_cell_w = i;
  else if (k == "far_cell_h") p->far_cell_h = i;
  else if (k == "lk_levels") p->lk_levels = i;
  else if (k == "lk_window") p->lk_window = i;
  else return false;
  return true;
}

// "name=value" for one of the station rule's settings (rover::slam::StationConfig); false when the name or value is not one.
bool set_station_param(rover::slam::StationConfig* c, const std::string& kv) {
  const std::size_t eq = kv.find('=');
  if (eq == std::string::npos) return false;
  const std::string k = kv.substr(0, eq);
  char* end = nullptr;
  const double d = std::strtod(kv.c_str() + eq + 1, &end);
  if (end == kv.c_str() + eq + 1 || *end != '\0') return false;
  if (k == "rest_v") c->rest_v = d;
  else if (k == "rest_w") c->rest_w = d;
  else if (k == "rest_s") c->rest_s = d;
  else if (k == "still_radius_m") c->still_radius_m = d;
  else if (k == "still_heading_rad") c->still_heading_rad = d;
  else if (k == "sweep_span_deg") c->sweep_span_deg = d;
  else if (k == "min_readings") c->min_readings = static_cast<int>(d);
  else if (k == "settle_s") c->settle_s = d;
  else if (k == "settle_deg") c->settle_deg = d;
  else if (k == "max_wait_s") c->max_wait_s = d;
  else if (k == "new_station_m") c->new_station_m = d;
  else if (k == "new_station_rad") c->new_station_rad = d;
  else return false;
  return true;
}

// "name=value" for one of the mapper's settings (rover::slam::MapConfig); false when the name or value is not one.
bool set_map_param(rover::slam::MapConfig* m, const std::string& kv) {
  const std::size_t eq = kv.find('=');
  if (eq == std::string::npos) return false;
  const std::string k = kv.substr(0, eq);
  char* end = nullptr;
  const double d = std::strtod(kv.c_str() + eq + 1, &end);
  if (end == kv.c_str() + eq + 1 || *end != '\0') return false;
  const int i = static_cast<int>(d);
  if (k == "pan_lag_ms") m->pan_lag_ns = static_cast<std::int64_t>(d * 1e6);
  else if (k == "pose_offset_ms") m->pose_offset_ns = static_cast<std::int64_t>(d * 1e6);
  else if (k == "axis_offset_deg") m->axis_offset_deg = d;
  else if (k == "sonar_ahead_m") m->sonar_ahead_m = d;
  else if (k == "hit_rate_max_dps") m->hit_rate_max_dps = d;
  else if (k == "free_rate_max_dps") m->free_rate_max_dps = d;
  else if (k == "sigma0_m") m->sigma0_m = d;
  else if (k == "sigma1_m") m->sigma1_m = d;
  else if (k == "rel_window_s") m->rel_window_s = d;
  else if (k == "jump_m") m->jump_m = d;
  else if (k == "no_echo_m") m->no_echo_m = d;
  else if (k == "clear_reach_m") m->clear_reach_m = d;
  else if (k == "shadow_scale") m->shadow_scale = d;
  else if (k == "free_trust_m") m->free_trust_m = d;
  else if (k == "far_floor") m->far_floor = static_cast<int>(d);
  else if (k == "run_one_edge_scale") m->run_one_edge_scale = d;
  else if (k == "run_step_m") m->run_step_m = d;
  else if (k == "run_span_m") m->run_span_m = d;
  else if (k == "run_flat_m") m->run_flat_m = d;
  else if (k == "run_min_width_deg") m->run_min_width_deg = d;
  else if (k == "run_max_width_deg") m->run_max_width_deg = d;
  else if (k == "weak_core") m->weak_hit[4] = i;
  else if (k == "clamp_lo") m->clamp_lo = i;
  else if (k == "clamp_hi") m->clamp_hi = i;
  else if (k == "tof") m->tof.enabled = i != 0;  // the time-of-flight frames of the recording (kEvTof) go on the map
  else if (k == "tof_free_delta") m->tof.free_delta = i;
  else if (k == "tof_hit_delta") m->tof.hit_delta = i;
  else if (k == "tof_no_target_clear_m") m->tof.no_target_clear_m = d;
  else if (k == "tof_height_m") m->tof.mount.height_m = d;
  else if (k == "tof_pitch_deg") m->tof.mount.pitch_deg = d;
  else if (k == "tof_ahead_m") m->tof.mount.ahead_m = d;
  else if (k == "layers") m->n_layers = std::max(1, std::min(rover::slam::MapConfig::kMaxLayers, i));
  else if (k.size() >= 9 && k.compare(0, 5, "layer") == 0 && k[5] >= '0' && k[5] <= '4' && k[6] == '_') {
    rover::slam::MapLayer& l = m->layers[k[5] - '0'];
    const std::string f = k.substr(7);
    if (f == "half") l.half_deg = d;
    else if (f == "free") l.free_delta = i;
    else if (f == "hit") l.hit_delta = i;
    else return false;
  } else {
    return false;
  }
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  using namespace rover::slam;
  if (argc < 2 || std::strcmp(argv[1], "--help") == 0 || std::strcmp(argv[1], "-h") == 0) {
    std::fputs(kUsage, argc < 2 ? stderr : stdout);
    return argc < 2 ? 2 : 0;
  }
  std::string dir = argv[1], csv, odom_csv, summary, conf_path, decoder_name, map_dir, truth_path, world_path;
  bool true_pose = false, stations_on = false, keyframes_on = false, floor_on = false, camera_only = false, no_range = false;
  std::string stall_csv, floor_overlay_dir, range_csv, probe_path, dump_path, seam_path, seam_dump_path;
  double probe_from = 0, probe_to = 0;
  int dump_every = 1;
  int floor_every = 1;
  std::vector<std::string> map_params, station_params, floor_params, odom_params, front_params;
  bool timing = false;
  bool despike = true;
  bool drop_imu = false;
  std::vector<std::pair<std::int64_t, std::int64_t>> gyro_cuts;
  rover::slam::FrontEndParams front;
  std::vector<std::pair<std::string, std::string>> overrides;
  int threads = -1;
  double from_s = 0, to_s = 0;
  for (int i = 2; i < argc; ++i) {
    const std::string_view a = argv[i];
    const auto val = [&]() -> const char* { return i + 1 < argc ? argv[++i] : nullptr; };
    const char* v = nullptr;
    if (a == "--no-despike") {
      despike = false;
    } else if (a == "--no-imu") {
      drop_imu = true;
    } else if (a == "--gyro-cut") {
      v = val();
      std::FILE* f = v != nullptr ? std::fopen(v, "r") : nullptr;
      if (f == nullptr) {
        std::fprintf(stderr, "slam-replay: --gyro-cut: cannot read %s\n", v != nullptr ? v : "(no file)");
        return 2;
      }
      long long c0 = 0, c1 = 0;
      int got = 0;
      bool ok = true;
      while (ok && (got = std::fscanf(f, "%lld %lld", &c0, &c1)) == 2) {
        ok = c1 > c0 && (gyro_cuts.empty() || c0 >= gyro_cuts.back().second);
        gyro_cuts.emplace_back(c0, c1);
      }
      std::fclose(f);
      if (!ok || got != EOF) {
        std::fprintf(stderr, "slam-replay: --gyro-cut: %s: each line is \"FROM TO\" in boot ns, in order, none overlapping\n", v);
        return 2;
      }
    } else if (a == "--time") {
      timing = true;
    } else if (a == "--csv" || a == "--odom" || a == "--summary" || a == "--conf" || a == "--decoder") {
      v = val();
      if (v == nullptr || *v == '\0') {
        std::fputs(kUsage, stderr);
        return 2;
      }
      (a == "--csv" ? csv : a == "--odom" ? odom_csv : a == "--summary" ? summary : a == "--conf" ? conf_path : decoder_name) = v;
    } else if (a == "--stall") {
      v = val();
      if (v == nullptr || *v == '\0') {
        std::fputs(kUsage, stderr);
        return 2;
      }
      stall_csv = v;
    } else if (a == "--set") {
      v = val();
      const std::string kv = v != nullptr ? v : "";
      const std::size_t eq = kv.find('=');
      if (eq == std::string::npos || eq == 0) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      overrides.emplace_back(kv.substr(0, eq), kv.substr(eq + 1));
    } else if (a == "--true-pose") {
      true_pose = true;
    } else if (a == "--stations") {
      stations_on = true;
    } else if (a == "--keyframes") {
      keyframes_on = true;
    } else if (a == "--floor") {
      floor_on = true;
    } else if (a == "--camera-only") {
      camera_only = floor_on = true;
    } else if (a == "--no-range") {
      no_range = true;
    } else if (a == "--floor-overlay") {
      v = val();
      if (v == nullptr || *v == '\0') {
        std::fputs(kUsage, stderr);
        return 2;
      }
      floor_overlay_dir = v;
    } else if (a == "--range-csv") {
      v = val();
      if (v == nullptr || *v == '\0') {
        std::fputs(kUsage, stderr);
        return 2;
      }
      range_csv = v;
    } else if (a == "--floor-probe") {
      v = val();
      const char* s0 = val();
      const char* s1 = val();
      if (v == nullptr || *v == '\0' || s0 == nullptr || s1 == nullptr || !to_double(s0, &probe_from) || !to_double(s1, &probe_to) || probe_to < probe_from) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      probe_path = v;
    } else if (a == "--floor-dump") {
      v = val();
      const char* ev = val();
      double e = 0;
      if (v == nullptr || *v == '\0' || ev == nullptr || !to_double(ev, &e) || e < 1) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      dump_path = v;
      dump_every = static_cast<int>(e);
    } else if (a == "--seam-log" || a == "--seam-dump") {
      v = val();
      if (v == nullptr || *v == '\0') {
        std::fputs(kUsage, stderr);
        return 2;
      }
      (a == "--seam-log" ? seam_path : seam_dump_path) = v;
    } else if (a == "--floor-every") {
      v = val();
      double d = 0;
      if (v == nullptr || !to_double(v, &d) || d < 1) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      floor_every = static_cast<int>(d);
    } else if (a == "--floor-param") {
      v = val();
      rover::slam::FloorConfig probe_cfg;
      if (v == nullptr || !set_floor_param(&probe_cfg, v)) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      floor_params.emplace_back(v);
    } else if (a == "--station-param") {
      v = val();
      rover::slam::StationConfig probe;
      if (v == nullptr || !set_station_param(&probe, v)) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      station_params.emplace_back(v);
    } else if (a == "--map" || a == "--truth" || a == "--world") {
      v = val();
      if (v == nullptr || *v == '\0') {
        std::fputs(kUsage, stderr);
        return 2;
      }
      (a == "--map" ? map_dir : a == "--truth" ? truth_path : world_path) = v;
    } else if (a == "--map-param") {
      v = val();
      rover::slam::MapConfig probe;
      if (v == nullptr || !set_map_param(&probe, v)) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      map_params.emplace_back(v);
    } else if (a == "--odom-param") {
      v = val();
      rover::slam::OdomConfig probe;
      if (v == nullptr || !set_odom_param(&probe, v)) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      odom_params.emplace_back(v);
    } else if (a == "--param") {
      v = val();
      if (v == nullptr || !set_param(&front, v)) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      front_params.emplace_back(v);
    } else if (a == "--threads" || a == "--from" || a == "--to") {
      v = val();
      double d = 0;
      if (v == nullptr || !to_double(v, &d) || (a == "--threads" && d > 4)) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      if (a == "--threads") threads = static_cast<int>(d);
      else if (a == "--from") from_s = d;
      else to_s = d;
    } else {
      std::fputs(kUsage, stderr);
      return 2;
    }
  }
  if (!conf_path.empty()) setenv("ROVER_CONF", conf_path.c_str(), 1);
  rover_conf::Conf conf = rover_conf::read("slam-replay");
  std::fprintf(stderr, "slam-replay: mount: %s\n", rover::slam::apply_recording_mount(&conf, dir).c_str());  // the recording's own (an old one: the old mast's)
  for (const auto& kv : overrides) {
    if (conf.count(kv.first) == 0) {
      std::fprintf(stderr, "slam-replay: --set: unknown setting %s\n", kv.first.c_str());
      return 2;
    }
    conf[kv.first] = kv.second;  // not range-checked: a tool for trying values (the file is checked when read)
  }
  const char* scale_key = rover::slam::floor_scale_key(conf);  // (after --set: it may name the odometry profile)
  bool scale_set = false;
  for (const auto& kv : overrides) scale_set = scale_set || kv.first == scale_key;
  if (scale_set)
    std::fprintf(stderr, "slam-replay: floor scale: %s (--set)\n", conf.at(scale_key).c_str());
  else if (!rover::slam::apply_recording_floor_scale(&conf, dir, !truth_path.empty(), "slam-replay"))
    return 2;

  ReplayOptions opt;
  opt.core = core_config_from(conf);
  opt.core.gyro_despike = despike;
  if (camera_only || no_range) opt.core.use_state_range = false;
  for (const std::string& kv : odom_params) set_odom_param(&opt.core.odom, kv);  // (validated above)
  // the settings' corner thresholds (slam_corner_min_eig_milli, slam_floor_corner_min_eig_milli), then the --param ones over them
  if (opt.core.corner_min_eig > 0.0) front.corner_min_eig = opt.core.corner_min_eig;
  if (opt.core.floor_corner_min_eig > 0.0) front.floor_corner_min_eig = opt.core.floor_corner_min_eig;
  for (const std::string& kv : front_params) set_param(&front, kv);
  opt.front = front;
  opt.threads = threads >= 0 ? threads : std::stoi(conf.at("slam_cv_threads"));
  opt.timing = timing;
  opt.from_s = from_s;
  opt.drop_imu = drop_imu;
  opt.gyro_cuts = gyro_cuts;
  opt.to_s = to_s;

#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  TjDecoder tj;
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
  LibjpegDecoder lj;
#endif
  GreyDecoder* dec = nullptr;
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  if (decoder_name.empty() || decoder_name == "tj") dec = tj.ok() ? &tj : nullptr;
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
  if (dec == nullptr && (decoder_name.empty() || decoder_name == "libjpeg")) dec = &lj;
#endif
  if (dec == nullptr) {
    std::fprintf(stderr, "slam-replay: no JPEG decoder%s in this build\n", decoder_name.empty() ? "" : (" '" + decoder_name + "'").c_str());
    return 1;
  }
  opt.decoder = dec;

  std::FILE* csv_file = nullptr;
  if (!csv.empty()) {
    csv_file = csv == "-" ? stdout : std::fopen(csv.c_str(), "w");
    if (csv_file == nullptr) {
      std::perror(csv.c_str());
      return 1;
    }
  }
  std::unique_ptr<CsvSink> csv_sink;  // its constructor writes the header
  if (csv_file != nullptr) csv_sink = std::make_unique<CsvSink>(csv_file, timing);
  std::FILE* odom_file = nullptr;
  if (!odom_csv.empty()) {
    odom_file = odom_csv == "-" ? stdout : std::fopen(odom_csv.c_str(), "w");
    if (odom_file == nullptr) {
      std::perror(odom_csv.c_str());
      return 1;
    }
  }
  std::unique_ptr<OdomCsvSink> odom_sink;
  if (odom_file != nullptr) odom_sink = std::make_unique<OdomCsvSink>(odom_file);
  std::FILE* stall_file = nullptr;
  if (!stall_csv.empty()) {
    stall_file = std::fopen(stall_csv.c_str(), "w");
    if (stall_file == nullptr) {
      std::perror(stall_csv.c_str());
      return 1;
    }
  }
  std::unique_ptr<StallCsvSink> stall_sink;
  if (stall_file != nullptr) stall_sink = std::make_unique<StallCsvSink>(stall_file);
  TeeSink tee_odom(odom_sink.get(), stall_sink.get());
  TeeSink tee(csv_sink.get(), &tee_odom);

  // The sonar map (mapper.hpp), when asked for: it takes the filter's pose from the results and every State.
  std::unique_ptr<Mapper> mapper;
  std::unique_ptr<MapFeed> feed;
  std::unique_ptr<TeeSink> tee_map;
  std::vector<TruthRow> truth;
  World world;
  if (!map_dir.empty()) {
    MapConfig mc = map_config_from(opt.core);
    for (const std::string& kv : map_params) set_map_param(&mc, kv);
    if (floor_on) {
      mc.floor.enabled = true;
      mc.floor.camera = opt.core.camera;
      if (camera_only) {  // main.cpp's settings with slam_range_sensor = none
        follow_mount(MountGeometry::from(opt.core.camera, std::stoi(conf.at("stream_width")) / 2, std::stoi(conf.at("stream_height")) / 2), &mc.floor);
        mc.floor.sonar_certifies = false;
        mc.floor.start_frames = 3;
        mc.floor.follower.expose_pct = 45;
        mc.floor.period_s = 0.1;
        mc.floor.far_confirm_m = 0.75;
        mc.floor.declare_strip = true;
        mc.floor.strip_seen = conf.at("slam_start_strip") == "seen";
        mc.floor.start_floor_only = conf.at("slam_start_learn") == "floor";
      }
      for (const std::string& kv : floor_params) set_floor_param(&mc.floor, kv);
    }
    mapper = std::make_unique<Mapper>(mc);
    if (timing) mapper->set_clock(&boot_ns);
    feed = std::make_unique<MapFeed>(mapper.get());
    if (!truth_path.empty()) {
      if (!load_truth(truth_path, &truth)) {
        std::fprintf(stderr, "slam-replay: cannot read the truth %s\n", truth_path.c_str());
        return 1;
      }
      feed->set_truth(truth, true_pose);
    } else if (true_pose || !world_path.empty()) {
      std::fputs("slam-replay: --true-pose and --world need --truth\n", stderr);
      return 2;
    }
    if (!world_path.empty() && !world.load(world_path)) {
      std::fprintf(stderr, "slam-replay: cannot read the world %s\n", world_path.c_str());
      return 1;
    }
    tee_map = std::make_unique<TeeSink>(&tee, feed.get());
    opt.state_tap = feed.get();
    opt.tof_tap = feed.get();
  } else if (!truth_path.empty() || true_pose || !world_path.empty() || !map_params.empty()) {
    std::fputs("slam-replay: --truth, --true-pose, --world and --map-param go with --map\n", stderr);
    return 2;
  }

  // The stations (station.hpp), when asked for: the detector takes the same poses and States as the mapper does.
  std::unique_ptr<StationFeed> stations;
  std::unique_ptr<KeyframeDescriber> describer;
  std::unique_ptr<KeyframeProbe> probe;
  ResultSink* head = tee_map ? static_cast<ResultSink*>(tee_map.get()) : &tee;
  if (stations_on) {
    StationConfig sc;
    sc.pan_sign = opt.core.pan_sign;
    for (const std::string& kv : station_params) set_station_param(&sc, kv);
    stations = std::make_unique<StationFeed>(sc, head, opt.state_tap);
    opt.state_tap = stations.get();
    head = stations.get();
    if (keyframes_on) {
      describer = make_orb_describer(500);
      KeyframeRule rule;
      rule.pan_lag_ns = map_config_from(opt.core).pan_lag_ns;
      rule.pan_tau_ns = static_cast<std::int64_t>(std::stoi(conf.at("slam_pan_tau_ms"))) * 1000000LL;
      probe = std::make_unique<KeyframeProbe>(dec, describer.get(), rule, stdout);
      stations->set_listener(probe.get());
      opt.frame_tap = probe.get();
    }
  } else if (!station_params.empty() || keyframes_on) {
    std::fputs("slam-replay: --station-param and --keyframes go with --stations\n", stderr);
    return 2;
  }
  // The camera's floor: its own decoder instance (the replay is one thread, but the feed is written for rs-map's) and a tap on the frames.
  std::unique_ptr<FloorFeed> floor_feed;
  std::unique_ptr<FloorReplayTap> floor_tap;
  std::unique_ptr<FloorOverlayWriter> overlays;
  std::unique_ptr<RangeStudyWriter> range_study;
  std::FILE* range_file = nullptr;
  std::FILE* probe_file = nullptr;
  std::unique_ptr<rover::slam::FloorProbe> floor_probe;
  std::unique_ptr<rover::slam::FloorDump> floor_dump;
  std::FILE* dump_file = nullptr;
  std::FILE* seam_file = nullptr;
  std::FILE* seam_dump_file = nullptr;
  std::unique_ptr<rover::slam::SeamLog> seam_log;
  std::unique_ptr<rover::slam::SeamDump> seam_dump;
  if ((!seam_path.empty() || !seam_dump_path.empty()) && !floor_on) {
    std::fputs("slam-replay: --seam-log and --seam-dump go with --map --floor\n", stderr);
    return 2;
  }
  if (!dump_path.empty() && !floor_on) {
    std::fputs("slam-replay: --floor-dump goes with --map --floor\n", stderr);
    return 2;
  }
  if (!probe_path.empty() && !floor_on) {
    std::fputs("slam-replay: --floor-probe goes with --map --floor\n", stderr);
    return 2;
  }
  if (!range_csv.empty() && !floor_on) {
    std::fputs("slam-replay: --range-csv goes with --map --floor\n", stderr);
    return 2;
  }
  if (floor_on) {
    if (!mapper) {
      std::fputs("slam-replay: --floor goes with --map\n", stderr);
      return 2;
    }
    floor_feed = std::make_unique<FloorFeed>(mapper.get(), dec, mapper->config().floor.period_s);
    if (timing) floor_feed->set_clock(&boot_ns);
    if (!floor_overlay_dir.empty()) {
      overlays = std::make_unique<FloorOverlayWriter>(dec, floor_overlay_dir, "floor", floor_every);
      mapper->set_floor_observer(overlays.get());
    }
    if (!range_csv.empty()) {
      range_file = std::fopen(range_csv.c_str(), "w");
      if (range_file == nullptr) {
        std::perror(range_csv.c_str());
        return 1;
      }
      range_study = std::make_unique<RangeStudyWriter>(range_file, overlays.get(), opt.core.camera);
      mapper->set_floor_observer(range_study.get());
    }
    if (!probe_path.empty()) {
      probe_file = std::fopen(probe_path.c_str(), "w");
      if (probe_file == nullptr) {
        std::perror(probe_path.c_str());
        return 1;
      }
      // a FloorObserver in front of whatever observer there is, and a FrameTap in front of whatever tap there is
      rover::slam::FloorObserver* prev = range_study ? static_cast<rover::slam::FloorObserver*>(range_study.get())
                                                     : static_cast<rover::slam::FloorObserver*>(overlays.get());
      floor_probe = std::make_unique<rover::slam::FloorProbe>(mapper->floor(), dec, probe_file, probe_from, probe_to, 40, prev, opt.frame_tap);
      mapper->set_floor_observer(floor_probe.get());
      opt.frame_tap = floor_probe.get();
    }
    if (!dump_path.empty()) {
      dump_file = std::fopen(dump_path.c_str(), "wb");
      if (dump_file == nullptr) {
        std::perror(dump_path.c_str());
        return 1;
      }
      rover::slam::FloorObserver* prev = floor_probe ? static_cast<rover::slam::FloorObserver*>(floor_probe.get())
                                                     : range_study ? static_cast<rover::slam::FloorObserver*>(range_study.get())
                                                                   : static_cast<rover::slam::FloorObserver*>(overlays.get());
      floor_dump = std::make_unique<rover::slam::FloorDump>(mapper->floor(), dec, dump_file, dump_every, prev, opt.frame_tap);
      mapper->set_floor_observer(floor_dump.get());
      opt.frame_tap = floor_dump.get();
    }
    if (!seam_dump_path.empty()) {
      seam_dump_file = std::fopen(seam_dump_path.c_str(), "wb");
      if (seam_dump_file == nullptr) {
        std::perror(seam_dump_path.c_str());
        return 1;
      }
      seam_dump = std::make_unique<rover::slam::SeamDump>(mapper->floor(), seam_dump_file, mapper->floor_observer());
      mapper->set_floor_observer(seam_dump.get());
    }
    if (!seam_path.empty()) {
      seam_file = std::fopen(seam_path.c_str(), "w");
      if (seam_file == nullptr) {
        std::perror(seam_path.c_str());
        return 1;
      }
      seam_log = std::make_unique<rover::slam::SeamLog>(mapper->floor(), seam_file, mapper->floor_observer());
      mapper->set_floor_observer(seam_log.get());
    }
    floor_tap = std::make_unique<FloorReplayTap>(floor_feed.get(), opt.frame_tap, overlays.get());
    opt.frame_tap = floor_tap.get();
  } else if (!floor_params.empty()) {
    std::fputs("slam-replay: --floor-param goes with --floor\n", stderr);
    return 2;
  }

  const ReplayResult r = replay_recording(dir, opt, head);
  if (mapper) mapper->finish();
  if (probe_file != nullptr) std::fclose(probe_file);
  if (dump_file != nullptr) std::fclose(dump_file);
  if (seam_file != nullptr) std::fclose(seam_file);
  if (seam_dump_file != nullptr) std::fclose(seam_dump_file);
  if (stations) stations->finish();
  if (csv_file != nullptr && csv_file != stdout) std::fclose(csv_file);
  if (odom_file != nullptr && odom_file != stdout) std::fclose(odom_file);
  if (stall_file != nullptr) std::fclose(stall_file);
  if (!r.ok) {
    std::fprintf(stderr, "slam-replay: %s\n", r.error.c_str());
    return 1;
  }
  std::FILE* out = stdout;
  if (!summary.empty()) {
    out = std::fopen(summary.c_str(), "w");
    if (out == nullptr) {
      std::perror(summary.c_str());
      return 1;
    }
  }
  print_replay_summary(out, dir, opt, r);
  int status = 0;
  if (stations) stations->print(out);
  if (probe) probe->print_totals();
  if (mapper) {
    FileMapSink sink(map_dir, mapper->config().cell_m);
    mapper->set_sink(&sink);
    mapper->publish();
    if (!sink.ok() || !write_map_images(mapper->grid(), feed->path(), map_dir, &mapper->sonar_grid())) {
      std::fprintf(stderr, "slam-replay: could not write the map to %s\n", map_dir.c_str());
      status = 1;
    }
    print_map_summary(out, *mapper, sink.tiles_written(), timing);
    if (floor_feed) {
      print_floor_summary(out, *mapper, *floor_feed, timing);
      // the two layers the published map is the fusion of
      std::string err;
      if (rover::recording_detail::make_dirs(map_dir + "/sonar", err) && rover::recording_detail::make_dirs(map_dir + "/camera", err)) {
        write_map_images(mapper->sonar_grid(), feed->path(), map_dir + "/sonar", &mapper->grid());
        write_map_images(mapper->floor()->camera_grid(), feed->path(), map_dir + "/camera", &mapper->grid());
      }
    }
    if (!world_path.empty() && feed->have_origin()) {
      ScoreConfig scfg;
      scfg.occupied_at = mapper->config().occupied_at;
      const MapScore sc = score_map(mapper->grid(), world, feed->frames(), feed->origin(), scfg);
      print_map_score(out, sc);
    }
  }
  if (out != stdout) std::fclose(out);
  return status;
}
