// Host test of what follows from the mount (pi/slam/mount_geometry.hpp) and of the recording's mount (pi/slam/recording_mount.hpp), rover-bot#226.
//   * With the OLD mast's settings every derived number comes out as the literal it replaced (stop 0.62 m, see-again 0.60, the no-floor mark 0.30, the
//     go-home blind stretch 0.60, the detector's 0.5 to 1.3 m, the learning patch's 0.55 m, the sensor's drop 0.45 m and its place 0.135 m).
//   * With the new head's design (the shipped defaults) they move with the picture: the blind strip's far edge is h / tan(half the vertical field + the
//     pitch down), about 0.56 m on the old mast and 0.30 m on the new head.
//   * meta.txt carries the effective mount, a replay reads a recording with its own, and a recording with no mount lines is an old-mast recording.
//   * pi/mounts/mast-2026-12-06.conf says what rover_conf.hpp's old_mast_values() says.
#include <sys/stat.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <string>

#include "explorer.hpp"
#include "mount_geometry.hpp"
#include "slam_config.hpp"

namespace {

using namespace rover::slam;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}
void near(double got, double want, double tol, const char* what) { check(std::fabs(got - want) <= tol, what, got, want); }

constexpr int kW = 324, kH = 243;

MountGeometry geo(const rover_conf::Conf& conf) { return MountGeometry::from(core_config_from(conf).camera, kW, kH); }

void test_old_mast_gives_the_old_literals() {
  const MountGeometry g = geo(defaults_old_mast());
  near(g.strip_scale(), 1.0, 1e-12, "the old mast's strip scale is 1");
  near(g.error_scale(), 1.0, 1e-12, "and its error scale");
  near(g.stop_m(), 0.62, 1e-9, "the far stop with the old mast is 0.62 m, as the literal was");
  near(g.see_near_m(), 0.60, 1e-9, "the see-again distance is 0.60 m");
  near(g.nofloor_mark_m(), 0.30, 1e-9, "the no-floor mark is 0.30 m");
  near(g.home_blind_m(), 0.60, 1e-9, "the go-home blind stretch is 0.60 m");
  near(g.home_min_range_m(), 0.5, 1e-9, "the detector's nearest range is 0.5 m");
  near(g.home_max_range_m(), 1.3, 1e-9, "and its farthest 1.3 m");
  near(g.drive_along_m(), 0.55, 1e-9, "the learning patch is driven over after 0.55 m");
  // Go home's distances, the old mast's literals (rover-bot#226: they must not move for the old mast)
  const ExploreConfig xc;
  near(g.home_stage_m(), 0.85, 1e-12, "the staging distance is 0.85 m");
  near(g.home_stage_min_m(), 0.75, 1e-12, "... its bounds 0.75");
  near(g.home_stage_max_m(), 0.90, 1e-12, "... and 0.90");
  near(g.home_final_max_m(), 1.05, 1e-12, "a sighting is driven to first beyond 1.05 m");
  near(g.home_glimpse_near_m(), 0.0, 1e-12, "the old mast stares at a glimpse where it stands");
  near(xc.home_glimpse_near_m, 0.0, 1e-12, "(ExploreConfig's literal too)");
  near(g.home_retrace_min_m(), 0.62, 1e-12, "the driven path's staging point is at least 0.62 m from the marker");
  near(g.home_retrace_max_m(), 1.30, 1e-12, "... and at most 1.30 m");
  near(xc.home_retrace_min_m, g.home_retrace_min_m(), 1e-12, "(ExploreConfig's literals ...");
  near(xc.home_retrace_max_m, g.home_retrace_max_m(), 1e-12, "... are these)");
  near(g.home_nofloor_near_m(), 1.30, 1e-12, "the tape is in the picture within 1.30 m of the origin");
  near(g.home_nofloor_exempt_m(), 1.10, 1e-12, "the final leg's no-floor exemption is 1.10 m");
  near(g.home_near_cert_m(), 0.80, 1e-12, "a leg near the tape is taken as clear for 0.80 m");
  near(xc.home_stage_m, g.home_stage_m(), 1e-12, "ExploreConfig's literals are the old mast's");
  near(xc.home_stage_min_m, g.home_stage_min_m(), 1e-12, "...");
  near(xc.home_stage_max_m, g.home_stage_max_m(), 1e-12, "...");
  near(xc.home_final_max_m, g.home_final_max_m(), 1e-12, "...");
  near(xc.home_nofloor_near_m, g.home_nofloor_near_m(), 1e-12, "...");
  near(xc.home_nofloor_exempt_m, g.home_nofloor_exempt_m(), 1e-12, "...");
  near(xc.home_near_cert_m, g.home_near_cert_m(), 1e-12, "...");
  near(xc.home_blind_m, g.home_blind_m(), 1e-12, "...");
  // the old literals the structs still carry are the same numbers
  const CameraStopConfig cs;
  near(cs.stop_m, g.stop_m(), 1e-9, "CameraStopConfig's literal stop is the old mast's");
  near(cs.see_near_m, g.see_near_m(), 1e-9, "... its see-again distance");
  near(cs.nofloor_mark_m, g.nofloor_mark_m(), 1e-9, "... its no-floor mark");
  const HomeMarkerParams hp;
  near(hp.min_range_m, g.home_min_range_m(), 1e-9, "the detector's literal range is the old mast's");
  near(hp.max_range_m, g.home_max_range_m(), 1e-9, "...");
  check(std::fabs(FloorConfig().drive_along_m - g.drive_along_m()) < 1e-9, "the floor layer's literal is the old mast's");
  // following the old mast changes nothing
  CameraStopConfig c2;
  follow_mount(g, &c2);
  check(c2.stop_m == cs.stop_m || std::fabs(c2.stop_m - cs.stop_m) < 1e-12, "follow_mount with the old mast leaves the stop as it was");
  near(c2.see_near_m, cs.see_near_m, 1e-12, "... and the see-again distance");
  // the strip's edge: h / tan(half the vertical field + the pitch down)
  const double formula = g.lens_height_m / std::tan(deg_to_rad(g.half_field_deg + g.pitch_down_deg));
  near(g.blind_far_m, formula, 0.01, "the old mast's strip edge is h / tan(half field + pitch down)");
  check(g.blind_far_m > 0.55 && g.blind_far_m < 0.58, "about 0.56 m", g.blind_far_m, 0.56);
  near(g.pitch_down_deg, -4.7, 0.15, "the old mast looks 4.7 degrees up at pan 0");
  near(g.lens_height_m, 0.165, 1e-12, "165 mm up");
  // the sensor
  const TofDerived td = TofDerived::from(old_mast_tof());
  near(td.drop_stop_m, 0.45, 1e-9, "the old mast's sensor drop stop is 0.45 m");
  near(td.band.hi_m, 0.4616, 0.001, "its lowest row's centre ray meets the floor at 0.46 m");
  TofStopConfig ts;
  follow_mount(td, 0.130, 0.050, old_mast_tof().ahead_m, &ts);
  near(ts.sensor_ahead_m, 0.135, 1e-9, "the sensor was 0.135 m ahead of the axle");
  near(ts.drop_stop_m, TofStopConfig().drop_stop_m, 1e-9, "following the old mast leaves the drop stop");
  near(ts.sensor_ahead_m, TofStopConfig().sensor_ahead_m, 1e-9, "and the sensor's place");
}

void test_new_head_follows_the_picture() {
  const rover_conf::Conf d = rover_conf::defaults();
  const MountGeometry g = geo(d);
  near(g.lens_height_m, 0.119, 1e-12, "the shipped lens height is the new head's 119 mm");
  near(g.pitch_down_deg, 0.0, 1e-9, "level");
  near(g.half_field_deg, 21.0, 0.05, "half the vertical field is 21 degrees");
  const double formula = g.lens_height_m / std::tan(deg_to_rad(g.half_field_deg + g.pitch_down_deg));
  near(g.blind_far_m, formula, 1e-6, "the new head's strip edge is h / tan(half field)");
  near(g.blind_far_m, 0.3095, 0.002, "about 0.31 m");
  near(g.horizon_row, kH / 2.0, 1e-9, "the horizon is the picture's middle row");
  check(g.strip_scale() > 0.50 && g.strip_scale() < 0.56, "the strip is a little over half what it was", g.strip_scale(), 0.53);
  near(g.error_scale(), 0.165 / 0.119, 1e-9, "a tilt error moves a floor point 1.39 times more at the same distance");
  near(g.stop_m(), 0.62 * g.strip_scale(), 1e-9, "the far stop moves with the strip");
  check(g.stop_m() < 0.35 && g.stop_m() > 0.30, "to about 0.34 m", g.stop_m(), 0.34);
  check(g.home_max_range_m() < 1.3 && g.home_max_range_m() > 1.0, "the detector looks less far: a tape line is as thick in rows at 1.10 m as it was at 1.3", g.home_max_range_m(), 1.10);
  // Go home's distances on the new head: inside its detector's window (0.27 to 1.10 m from the pivot), the whole triangle (0.09 m nearer to 0.17 m farther
  // than its centroid) in view from the staging pose, the first-stop distance short of the window's far end
  near(g.home_stage_m(), 0.638, 0.01, "the staging distance is about 0.64 m");
  check(g.home_stage_m() - 0.0866 > g.home_min_range_m() + 0.1 && g.home_stage_m() + 0.1732 < g.home_max_range_m(), "the whole triangle is in the detector's window from the staging pose", g.home_stage_m(), 0.64);
  check(g.home_stage_min_m() < g.home_stage_m() && g.home_stage_m() < g.home_stage_max_m(), "the bounds enclose it");
  near(g.home_final_max_m(), 1.05 * 1.104 / 1.3, 0.01, "a sighting is driven to first beyond about 0.89 m");
  check(g.home_final_max_m() < g.home_max_range_m(), "... short of the window's far end", g.home_final_max_m(), g.home_max_range_m());
  near(g.home_glimpse_near_m(), g.home_stage_m() + 0.25, 1e-12, "a glimpse beyond a quarter metre past the staging distance is driven nearer to");
  check(g.home_retrace_min_m() < g.home_stage_m() && g.home_retrace_max_m() > g.home_stage_m() && g.home_retrace_max_m() < 1.3, "the driven path's staging window is the detector's", g.home_retrace_max_m(), 1.08);
  near(g.home_nofloor_near_m(), g.home_max_range_m(), 1e-12, "the tape is in the picture within the detector's far end");
  check(g.home_near_cert_m() < 0.80 && g.home_nofloor_exempt_m() < 1.10, "and the other two are shorter too");
  check(g.drive_along_m() < 0.55 && g.drive_along_m() > 0.1, "the learning patch is nearer the lens: driven over after about 0.21 m", g.drive_along_m(), 0.21);
  // the picture's row at 1 m stands for a larger distance: the same row of pixels at 1 m is 1.45 times coarser
  const MountGeometry o = geo(defaults_old_mast());
  near(g.m_per_px_1m / o.m_per_px_1m, 1.45, 0.08, "a row at 1 m stands for 1.45 times the distance it did");
  // the sensor: the shipped place (23 mm ahead, 21 mm left, at the lens's height)
  const TofMount tm = tof_mount_from(d, core_config_from(d).camera);
  near(tm.ahead_m, 0.023, 1e-12, "the sensor is 23 mm ahead of the pan axis");
  near(tm.left_m, 0.021, 1e-12, "21 mm to the left");
  near(tm.height_m, 0.119, 1e-12, "at the lens's height (slam_tof_height_mm = 0)");
  near(tm.pitch_deg, 0, 0, "no pitch");
  const TofDerived td = TofDerived::from(tm);
  near(td.band.hi_m, 0.3326, 0.003, "its lowest row's centre ray meets the floor at about 0.33 m");
  check(td.band.lo_m < td.band.hi_m && td.band.lo_m > 0.26 && td.band.lo_m < 0.30, "and the cone's lower edge at about 0.29 m", td.band.lo_m, 0.29);
  near(td.drop_stop_m, 0.45 + (td.band.hi_m - 0.4616), 0.002, "the drop stop moves with the row");
  // a mount set in settings is followed: a lens 10 mm higher moves the edge in proportion
  rover_conf::Conf e = d;
  e["slam_mount_height_mm"] = "129";
  e["slam_cam_height_mm"] = "129";
  near(geo(e).blind_far_m / g.blind_far_m, 129.0 / 119.0, 0.01, "the strip's edge is in proportion to the height");
  e["slam_tof_height_mm"] = "130";
  near(tof_mount_from(e, core_config_from(e).camera).height_m, 0.130, 1e-12, "slam_tof_height_mm sets the sensor's own height");
  // the camera's place along the body: the pan axis (80 mm) plus the lens (27 mm)
  near(std::stod(d.at("slam_cam_ahead_mm")) - std::stod(d.at("slam_mount_lens_ahead_mm")), 80.0, 1e-9, "the pan axis is still 80 mm ahead of the axle");
}

std::string tmp_dir() {
  char b[] = "/tmp/mount_geometry_XXXXXX";
  if (mkdtemp(b) == nullptr) {
    std::fprintf(stderr, "mkdtemp failed\n");
    std::exit(2);
  }
  return b;
}
void write_file(const std::string& path, const std::string& text) {
  std::ofstream o(path, std::ios::binary);
  o << text;
}

// Which floor scale a replay uses: the recording's when it is held against a truth or simulated, else the settings' (recording_mount.hpp).
void test_floor_scale_choice(const std::string& mounts, const std::string& geometry) {
  const std::string key = "slam_floor_scale_permille", sim = "imu=no (a simulated gyro)\n";
  const std::string real73 = mounts + geometry + "; floor scale x0.73, fitted\n", twin73 = real73 + sim;
  const rover_conf::Conf d = rover_conf::defaults();  // 1150
  const auto run = [&](const std::string& meta, bool truth, const std::string& force, bool conf_mount, int want, bool from_recording, bool warns, const char* what) {
    rover_conf::Conf c = d;
    const FloorScaleChoice r = choose_floor_scale(&c, meta, truth, force, conf_mount);
    check(r.ok && r.permille == want && c.at(key) == std::to_string(want) && r.from_recording == from_recording && r.warning.empty() != warns, what, r.permille, want);
  };
  run(real73, false, "", false, 1150, false, true, "a real recording: the settings', and a warning that they differ");
  run(real73, true, "", false, 730, true, true, "... held against a truth: its own");
  run(twin73, false, "", false, 730, true, true, "a simulated recording: its own");
  run(mounts + geometry + "\nimu_dev=the twin's simulated hub\n", false, "", false, 1000, true, true, "... by its simulated IMU, driven at 1");
  run(mounts + geometry + "; floor scale x1.15, fitted\n", false, "", false, 1150, false, false, "a real recording at the settings' scale: no warning");
  run(twin73, true, "settings", false, 1150, false, true, "forced to the settings'");
  run(real73, false, "recording", false, 730, true, true, "forced to the recording's");
  run(twin73, true, "", true, 1150, false, true, "ROVER_MOUNT=conf: the scale goes with the mount");
  run(twin73, true, "recording", true, 730, true, true, "... unless it is forced");
  run(geometry + "; floor scale x0.73, fitted\n" + sim, true, "", false, 1150, false, true, "simulated before the mount lines: the settings', with the warning");
  run(sim, true, "", false, 1150, false, false, "simulated and no scale said: the settings'");
  run("", false, "", false, 1150, false, false, "no meta.txt");
  {  // meta.txt has hundredths: a setting within them is the exact one
    rover_conf::Conf c = d;
    c[key] = "734";
    check(choose_floor_scale(&c, twin73, true, "", false).permille == 734 && c.at(key) == "734", "734 written as x0.73 stays 734");
  }
  {  // the twin's odometry profile reads a key of its own
    rover_conf::Conf c = d;
    c["slam_odom_profile"] = "twin";
    choose_floor_scale(&c, twin73, true, "", false);
    check(c.at("slam_twin_floor_scale_permille") == "730" && c.at(key) == "1150" && std::fabs(core_config_from(c).camera.floor_scale - 0.73) < 1e-9, "the twin profile's key");
  }
  {
    rover_conf::Conf c = d;
    check(!choose_floor_scale(&c, twin73, true, "own", false).ok, "ROVER_FLOOR_SCALE with another word stops");
    check(!choose_floor_scale(&c, sim, true, "recording", false).ok, "... and so does asking for a scale the recording does not say");
    check(c.at(key) == "1150", "with the settings untouched");
  }
  {  // from a directory: the run's truth.csv beside the recording
    const std::string dir = tmp_dir(), rec = dir + "/rec";
    ::mkdir(rec.c_str(), 0755);
    write_file(rec + "/meta.txt", real73);
    rover_conf::Conf c = d;
    check(apply_recording_floor_scale(&c, rec, false, "test") && c.at(key) == "1150", "a directory with no truth beside it");
    check(apply_recording_floor_scale(&c, rec, true, "test") && c.at(key) == "730", "... and a truth given");
    write_file(dir + "/truth.csv", "boot_ns,sim_t,x,y,yaw\n");
    c = d;
    check(apply_recording_floor_scale(&c, rec + "/", false, "test") && c.at(key) == "730", "truth.csv beside the recording");
    ::unlink((rec + "/meta.txt").c_str());
    ::unlink((dir + "/truth.csv").c_str());
    ::rmdir(rec.c_str());
    ::rmdir(dir.c_str());
  }
}

void test_recording_mount() {
  const rover_conf::Conf d = rover_conf::defaults();
  // what roverslam writes: every mount key, "mount_" and the key
  std::string meta = "format=1\nroverslam=test\n";
  for (const auto& kv : mount_meta_lines(d)) meta += kv.first + "=" + kv.second + "\n";
  check(meta.find("mount_slam_cam_height_mm=119\n") != std::string::npos, "meta.txt says the lens's height");
  check(meta.find("mount_slam_tof_left_mm=21\n") != std::string::npos, "... the sensor's place");
  check(meta.find("mount_slam_mount_lens_ahead_mm=27\n") != std::string::npos, "... the lens's reach");
  std::size_t nkeys = 0;
  rover_conf::mount_keys(&nkeys);
  check(mount_meta_lines(d).size() == nkeys, "one line for each mount key", static_cast<double>(mount_meta_lines(d).size()), static_cast<double>(nkeys));
  // a recording made with the new head, replayed with settings that say something else: it reads its own
  {
    rover_conf::Conf c = defaults_old_mast();
    check(apply_mount_text(&c, meta) == "recording", "a recording with mount lines is read with them");
    near(std::stod(c.at("slam_cam_height_mm")), 119, 0, "its height");
    near(std::stod(c.at("slam_mount_axis_pitch_decideg")), 0, 0, "its angles");
    near(geo(c).blind_far_m, 0.3095, 0.002, "and the geometry is the new head's");
  }
  // a recording with a different mount (the calibration's answer) is read as it is
  {
    rover_conf::Conf c = d;
    const std::string m2 = "format=1\nmount_slam_cam_height_mm=121\nmount_slam_mount_height_mm=121\nmount_slam_mount_pitch_decideg=-12\n";
    apply_mount_text(&c, m2);
    near(c.at("slam_cam_height_mm") == "121" ? 1 : 0, 1, 0, "a measured height");
    check(c.at("slam_mount_pitch_decideg") == "-12", "a measured pitch");
    check(c.at("slam_tof_left_mm") == "21", "a key the recording does not name keeps the setting's");
  }
  // a recording with no mount lines is an old-mast recording
  {
    rover_conf::Conf c = d;
    check(apply_mount_text(&c, "format=1\nroverslam=0.9\nimu_status=on\n") == "old-mast", "a recording with no mount lines is the old mast's");
    check(c.at("slam_cam_height_mm") == "165" && c.at("slam_mount_height_mm") == "165" && c.at("slam_mount_lens_ahead_mm") == "50" &&
              c.at("slam_mount_pitch_decideg") == "-27" && c.at("slam_cam_ahead_mm") == "130",
          "with the old mast's values");
    const MountGeometry g = geo(c);
    near(g.stop_m(), 0.62, 1e-9, "and every derived number is as it was");
    near(g.pitch_down_deg, -4.7, 0.15, "4.7 degrees up");
  }
  // the floor scale the run was driven with: said by the geometry line, 1000 when that line says none, 0 (keep the settings') when there is no telling
  {
    const std::string g = "frontend_geometry=focal 632.0 px at 648 wide, height 0.267 m, tilt 0.0 deg down, calibrated";
    check(recording_floor_scale_permille(meta + g + "; floor scale x0.73, fitted to taped drives 2026-12-07 (+-0.2)\nx=1\n") == 730, "a scale of 0.73");
    check(recording_floor_scale_permille(g + "; floor scale x1.15, fitted\n" + meta) == 1150, "... on the first line");
    check(recording_floor_scale_permille(meta + g + "\nnote=floor scale x0.73\n") == 1000, "a geometry line that names no scale: 1, whatever another line says");
    check(recording_floor_scale_permille(meta) == 0, "no geometry line");
    check(recording_floor_scale_permille("format=1\n" + g + "; floor scale x2.10, fitted\n") == 0, "no mount lines: its scale was fitted for another camera");
    check(recording_floor_scale_permille(meta + g + "; floor scale x9.00, fitted\n") == 0, "a scale no setting may have");
    test_floor_scale_choice(meta, g);
  }
  // from a directory: a meta.txt with, one without, none at all
  {
    const std::string dir = tmp_dir();
    write_file(dir + "/meta.txt", meta);
    rover_conf::Conf c = defaults_old_mast();
    check(apply_recording_mount(&c, dir) == "recording" && c.at("slam_cam_height_mm") == "119", "a directory with mount lines in meta.txt");
    write_file(dir + "/meta.txt", "format=1\nroverslam=0.9\n");
    rover_conf::Conf c2 = d;
    check(apply_recording_mount(&c2, dir) == "old-mast" && c2.at("slam_cam_height_mm") == "165", "a directory whose meta.txt has none: the old mast's");
    ::unlink((dir + "/meta.txt").c_str());
    rover_conf::Conf c3 = d;
    check(apply_recording_mount(&c3, dir) == "old-mast" && c3.at("slam_cam_height_mm") == "165", "a directory with no meta.txt: the old mast's");
    ::rmdir(dir.c_str());
  }
}

// pi/mounts/mast-2026-12-06.conf and old_mast_values() say the same.
void test_mast_file() {
  const std::string f = __FILE__;
  const std::string path = (f.rfind('/') == std::string::npos ? std::string(".") : f.substr(0, f.rfind('/'))) + "/../mounts/mast-2026-12-06.conf";
  std::ifstream in(path);
  check(static_cast<bool>(in), "pi/mounts/mast-2026-12-06.conf is there");
  std::map<std::string, std::string> file;
  std::string line;
  while (std::getline(in, line)) {
    line = rover_conf::trim(line.substr(0, line.find('#')));
    const std::size_t eq = line.find('=');
    if (line.empty() || eq == std::string::npos) continue;
    file[rover_conf::trim(line.substr(0, eq))] = rover_conf::trim(line.substr(eq + 1));
  }
  const std::map<std::string, std::string> code = old_mast_mount();
  check(file == code, "the mast file and the code's old mast values are the same settings", static_cast<double>(file.size()), static_cast<double>(code.size()));
  for (const auto& kv : code) {
    const auto it = file.find(kv.first);
    check(it != file.end() && it->second == kv.second, kv.first.c_str());
  }
  // every key of the file is a setting the reader knows, with a value it accepts
  const rover_conf::Conf d = rover_conf::defaults();
  for (const auto& kv : file) check(d.count(kv.first) == 1, ("a known setting: " + kv.first).c_str());
}

}  // namespace

// The old and the new numbers side by side (docs/2026-12-14-new-head-geometry.md's table is this output).
void print_table() {
  const MountGeometry o = geo(defaults_old_mast()), n = geo(rover_conf::defaults());
  const rover_conf::Conf od = defaults_old_mast(), nd = rover_conf::defaults();
  const TofDerived to = TofDerived::from(tof_mount_from(od, core_config_from(od).camera)), tn = TofDerived::from(tof_mount_from(nd, core_config_from(nd).camera));
  std::printf("%-44s %10s %10s\n", "derived number (m unless noted)", "old mast", "new head");
  const auto row = [](const char* name, double a, double b) { std::printf("%-44s %10.4f %10.4f\n", name, a, b); };
  row("lens height", o.lens_height_m, n.lens_height_m);
  row("pitch down at pan 0 (deg)", o.pitch_down_deg, n.pitch_down_deg);
  row("half vertical field (deg)", o.half_field_deg, n.half_field_deg);
  row("horizon row (half-size picture)", o.horizon_row, n.horizon_row);
  row("blind strip far edge", o.blind_far_m, n.blind_far_m);
  row("learning patch middle", o.patch_mid_m, n.patch_mid_m);
  row("floor one picture row stands for at 1 m", o.m_per_px_1m, n.m_per_px_1m);
  row("tilt error scale (sigma at the same x)", o.error_scale(), n.error_scale());
  row("far camera stop (CameraStopConfig stop_m)", o.stop_m(), n.stop_m());
  row("see-again distance (see_near_m)", o.see_near_m(), n.see_near_m());
  row("no-floor mark (nofloor_mark_m)", o.nofloor_mark_m(), n.nofloor_mark_m());
  row("go-home blind stretch (home_blind_m)", o.home_blind_m(), n.home_blind_m());
  row("home detector nearest range", o.home_min_range_m(), n.home_min_range_m());
  row("home detector farthest range", o.home_max_range_m(), n.home_max_range_m());
  row("go-home staging distance (home_stage_m)", o.home_stage_m(), n.home_stage_m());
  row("go-home first-stop distance (home_final_max_m)", o.home_final_max_m(), n.home_final_max_m());
  row("go-home tape-in-picture distance (nofloor_near)", o.home_nofloor_near_m(), n.home_nofloor_near_m());
  row("go-home final leg no-floor exemption", o.home_nofloor_exempt_m(), n.home_nofloor_exempt_m());
  row("go-home leg near the tape taken as clear", o.home_near_cert_m(), n.home_near_cert_m());
  row("learning patch driven over after (drive_along_m)", o.drive_along_m(), n.drive_along_m());
  row("sensor lowest row, cone edge on the floor", to.band.lo_m, tn.band.lo_m);
  row("sensor lowest row, centre ray on the floor", to.band.hi_m, tn.band.hi_m);
  row("sensor drop stop (drop_stop_m)", to.drop_stop_m, tn.drop_stop_m);
}

int main() {
  print_table();
  test_old_mast_gives_the_old_literals();
  test_new_head_follows_the_picture();
  test_recording_mount();
  test_mast_file();
  if (failures != 0) {
    std::fprintf(stderr, "%d failure(s)\n", failures);
    return 1;
  }
  std::puts("test_mount_geometry: ok");
  return 0;
}
