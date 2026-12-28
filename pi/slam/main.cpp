// roverslam: the rover's on-board SLAM program (docs/slam.md). It takes in everything the estimator
// needs, on the boot clock (the camera's frames at 15 a second, the BNO085's three reports at 100 Hz,
// the rover's State and commands from the bus), checks it, runs the camera front end and the odometry
// filter, and publishes the filter's pose on the bus (robot/<id>/pose, once for each frame, from the bus
// thread). With --record DIR it also records what it is fed to a directory that the replay tool and the
// tests read back (pi/vision/recording.hpp, pi/slam/messages.hpp), and the filter's output as odom.csv.
//
//   roverslam [--record DIR] [--seconds N] [options]
//   roverslam --version | --help
//
// It runs as a service on the Pi (pi/roverslam.service, installed by make deploy): the bus required, and with
// slam_record_dir set (the deployed setting) one recording for each exploring run, begun and ended by the run
// itself (pi/slam/run_recording.hpp). One process owns the IMU's I2C bus: a second refuses to start (make
// slam-record stops the service, records, and starts it again).
#include <pthread.h>
#include <signal.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "../rover_conf.hpp"
#include "../vision/recording.hpp"
#include "boot_clock.hpp"
#include "corrector_setup.hpp"
#include "floor_model_store.hpp"
#include "frame_source.hpp"
#include "imu_probe.hpp"
#include "sensor_presence.hpp"
#include "sim_imu_bus.hpp"
#include "keyframe_http.hpp"
#include "loaded_keyframes.hpp"
#include "map_dir.hpp"
#include "map_files.hpp"
#include "odom_csv.hpp"
#include "pose_publisher.hpp"
#include "rec_publish.hpp"
#include "rec_ring.hpp"
#include "saved_map_answer.hpp"
#include "mount_geometry.hpp"
#include "recording_mount.hpp"
#include "run_recording.hpp"
#include "single_owner.hpp"
#include "slam_app.hpp"
#include "slam_config.hpp"
#include "start_rule.hpp"
#include "summary.hpp"
#include "trail_wire.hpp"
#include "../tof/tof_node.hpp"
#include "../tof/tof_source.hpp"

#if defined(ROVERSLAM_HAVE_OPENCV)
#include "orb_describer.hpp"
#include "tracker_factory.hpp"
#endif

#if defined(ROVERSLAM_HAVE_TURBOJPEG)
#include "tj_decoder.hpp"
#elif defined(ROVERSLAM_HAVE_LIBJPEG)
#include "jpeg_decoder.hpp"  // a machine with libjpeg but not turbojpeg.h (the lab server, the twin's tests)
#endif
#if defined(ROVERSLAM_HAVE_ZENOH)
#include "bus_source.hpp"
#endif

#ifndef ROVERSLAM_VERSION
#define ROVERSLAM_VERSION "0.1.0"
#endif

namespace {

using namespace rover::slam;

// A bus object a stuck helper thread still uses is never freed: its owner lets go of it into here (the process exits without unwinding).
void* volatile g_abandoned_bus = nullptr;

// The re-anchor's ledger (map_ledger.hpp): the cells it may keep, 4 bytes each (32 MB). A run that draws more stops keeping it, and its later corrections
// move the frame only (corr_reanchor_failures).
constexpr std::size_t kLedgerMaxEntries = std::size_t{8} * 1024 * 1024;

volatile std::sig_atomic_t g_signal = 0;
void on_signal(int) { g_signal = 1; }

// The time-of-flight sensor on the IMU's bus (slam_tof_read; pi/tof/tof_source.hpp says why these numbers): its address, the longest
// transaction (the bench's tof_dump default, 2026-12-14) and the pause after each one, in which the IMU's waiting poll takes the bus.
constexpr int kTofAddress = 0x29;
constexpr std::size_t kTofChunkBytes = 128;
constexpr std::uint32_t kTofYieldMs = 1;

// The IMU on the Pi's I2C bus; its pauses are on the boot clock.
// TWIN ONLY: with simulate() (--sim-imu-hang) the bus is the twin's simulated hub that hangs at a set time (sim_imu_bus.hpp), and no device is opened.
class PiImuBus {
 public:
  void sleep_until(std::int64_t t_ns) { sleep_until_boot(t_ns); }
  void simulate() { sim_.reset(new rover::slam::SimImuBus); }
  void hang_at(std::int64_t t_ns) { sim_->hang_at(t_ns); }  // (after simulate())
  bool open(const char* dev, int address) { return sim_ ? true : i2c_.open(dev, address); }
  rover::bno08x::ReadResult read_packet(std::uint8_t* buf, std::size_t cap) { return sim_ ? sim_->read_packet(buf, cap) : i2c_.read_packet(buf, cap); }
  bool write_packet(const std::uint8_t* pkt, std::size_t len) { return sim_ ? sim_->write_packet(pkt, len) : i2c_.write_packet(pkt, len); }
  std::int64_t now_ns() { return sim_ ? sim_->now_ns() : i2c_.now_ns(); }

 private:
  rover::bno08x::LinuxI2c i2c_;
  std::unique_ptr<rover::slam::SimImuBus> sim_;
};

struct Options {  // NOLINT(clang-analyzer-optin.performance.Padding): one per run, grouped by meaning
  std::string url;
  std::string record;
  int fwd_look = -1;        // --explore-fwd-look N: forward looks in a row between sweeps (camera range only; -1: the default, 0 = off; 3 is the value tried)
  int look_giveup = -1;     // --explore-look-giveup N: a frontier is given up at the Nth look at it from the same place (-1: the default, 2; camera only)
  int look_sweep = -1;      // --explore-look-sweep DEG: the half-sweep of a look at a frontier (-1: the default, 30; 0: the station's own; camera only)
  int roll = -1;           // --explore-roll 0|1: carry a leg on from where the rover is, with no station (camera range only; -1: the default, 1)
  int stop_aborts = -1;    // --explore-stop-aborts 0|1: a camera stop counts toward "no leg could be driven" (-1: the default, 1)
  int fast_start = -1;      // --explore-fast-start 0|1: a camera stop with under 0.12 m travelled does not back off or sweep (camera only; -1: the default, 1)
  int second_looks = -1;    // --explore-second-looks N: "no leg could be driven" is put off N times for a second look (camera only; -1: the default, 1)
  int retry_passes = -1;    // --explore-retry N: passes that forget the given-up frontiers (camera range only; -1: the default, 1)
  bool no_record = false;
  double seconds = 0;
  bool decode = true;
  bool frontend = true;
  int cv_threads = 2;
  int pan_tau_ms = 0;       // slam_pan_tau_ms: the head's first-order lag, for the keyframes' pan
  bool imu = true;
  bool bus = true;
  bool rec_publish = true;  // --no-rec-publish: the run's record is not published (rec/*, rec_publish.hpp)
  bool pose = true;         // publish the pose on the bus (needs the bus)
  bool map = true;          // run the sonar mapper and publish its tiles on the bus (needs the bus)
  bool floor = false;       // the camera's floor in the map as well (needs the map)
  bool range_none = false;  // no range sensor, the camera is the explorer's (rover-bot#123): resolved by rover_conf::range_sensor_is_none() once the arguments are read
  std::string range_setting = "auto", range_flag;  // slam_range_sensor, and what --range-sensor said ("" = not given)
  std::string range_why;                           // which of them decided, for the start-up line
  // The close approach and the body (docs/2026-12-09-close-approach.md): slam_camera_stop, slam_rest_gap_mm, slam_body_half_mm, slam_body_margin_mm,
  // slam_body_front_mm; --camera-stop, --rest-gap, --body-half, --body-margin, --body-front override them.
  bool near_stop = true;
  bool floor_v2 = false;  // slam_floor_model = v2 (floor_follower.hpp FloorParams::model)
  bool strip_seen = false;  // slam_start_strip = seen (floor_layer.hpp FloorConfig::strip_seen)
  bool start_creep = false;  // slam_start_creep = on (start_creep.hpp)
  bool start_floor_only = false;  // slam_start_learn = floor (floor_layer.hpp FloorConfig::start_floor_only)
  std::string floor_seam = "observe";  // slam_floor_seam: off | observe | cross (docs/2026-12-10-floor-seam.md)
  std::string tilt_mode = "stop";      // slam_tilt_stop: off | watch | stop (tilt_watch.hpp, docs/2026-12-11-tilt-stop.md)
  int rest_gap_mm = 80, body_half_mm = 83, body_margin_mm = 17, body_front_mm = 100;
  int camera_view_hz = 4;  // slam_camera_view (off: 0) and slam_camera_view_hz: the console's overlay (camera_view.hpp)
  // The home marker (docs/2026-12-09-home-fix.md): slam_home_marker / --home-marker (off, watch or fix: whether a NEW map's origin is the yellow
  // triangle, and whether its fixes are applied), and the fix's numbers (slam_home_*). home_fix is the mode this run resolved to.
  std::string home_setting = "auto", home_flag, home_fix = "off";
  int home_rate_dhz = 30, home_finds = 4, home_window_ms = 1500, home_point_finds = 3, home_cap_mm = 2000, home_guard_base_mm = 0, home_guard_per_m_mm = 0, home_size_prior_mm = 0, home_speed_mmps = 100, home_turn_dps = 20;
  // Mapping while a person drives (docs/2026-12-10-mapping-while-driven.md): slam_view_keyframes, slam_view_d_mm, slam_view_deg, slam_view_gap_ms.
  bool view_keyframes = true;
  int view_d_mm = 500, view_deg = 30, view_gap_ms = 2000;
  std::string map_id;       // the map's id on the bus (default map-YYYYMMDD-HHMMSS, UTC, at start)
  double map_full_s = 60;   // a full map on the bus this often
  std::string map_dump;     // at the end, write the map's tiles to this directory (slam-replay --map's files)
  bool keep = true;         // stations, keyframes and the saved map (needs the map)
  bool keyframes = true;    // keep and announce keyframes (needs the maps' directory and the HTTP port)
  std::string maps_dir;     // where maps are saved ("" = nowhere)
  bool continue_map = false;  // go on with a saved map (--map-id names it, else the newest) instead of a new one
  std::string map_start = "verified";  // the start rule: verified (the default), continue, new, or load (the console's); see docs/slam.md
  bool map_id_given = false;
  bool corrections = false; // match each new station against the old ones and correct the map (live_correction.hpp; needs keyframes)
  bool corrections_shadow = false;  // the same, applying nothing: corrections.csv says what it WOULD do (slam_corrections = shadow)
  std::string corrections_setting = "auto", corrections_flag;  // slam_corrections / --corrections-mode, --corrections, --no-corrections
  std::string corrections_redraw = "reanchor";  // slam_corrections_redraw: what an applied correction does to the map already drawn (reanchor, sweeps, none)
  std::string pose_fix = "off";   // --pose-fix off|shadow|on: the pose fixes of --corrections (corrector.hpp FixGateConfig; docs/2026-12-08-pose-corrections.md)
  std::string corrections_trace;  // a CSV of every station and every candidate pair with the matcher's and the gate's verdict ("" = none)
  int http_port = 8081;     // 0 = no HTTP
  std::string keyframe_host;  // the host in each keyframe's URL ("" = <hostname>.local)
  bool require_bus = false; // exit 1 when the bus session cannot be opened (the service: systemd then restarts it)
  bool quiet = false;
  double status_s = 10;
  std::string robot_id = "rover";
  std::string connect = "tcp/127.0.0.1:7447";
  std::string imu_dev;
  int imu_addr = 0x4B;
  std::uint32_t grv_us = 0, gyro_us = 0, accel_us = 0;
  double poll_ms = 4;   // slam_imu_poll_ms
  bool keep_imu = false;
  // The explorer (explore_service.hpp): off unless --explore is given, and never set by /etc/rover.conf, so the
  // service on the Pi does not drive by itself.
  bool explore = false;
  bool explore_exit = false;
  std::string explore_trace;
  ExploreConfig explore_cfg;
  std::string off_limits_text;  // the off-limits rectangles as they were given (--off-limits, else slam_off_limits): the start says them
  // TWIN ONLY: the twin's simulated gyro (and, with --sim-true-pose, its true pose) from a file the twin appends to.
  // Refused unless the odometry profile is the twin's (slam_odom_profile = twin) and there is no real IMU.
  std::string sim_sensors;
  std::string sim_tof;     // TWIN ONLY: the twin's time-of-flight frames (--sim-tof, rover-bot#143)
  double sim_imu_hang_s = -1;  // TWIN ONLY: --sim-imu-hang S: the IMU is a simulated hub whose bus blocks for ever S s after the first run begins (-1: off; sim_imu_bus.hpp)
  bool tof = false;        // the time-of-flight sensor beside the camera (rover_conf::range_sensor_is_tof)
  bool tof_flip_cols = true, tof_flip_rows = false;  // slam_tof_flip_cols / _rows: the sensor's orientation on this mount (tof_frame.hpp orient_tof)
  bool require_imu = false;  // slam_require_imu: an IMU that is configured and silent refuses a run (default: the run goes ahead, declared "no gyro")
  int imu_window_ms = 1500;  // slam_imu_window_ms: the IMU is "there" while a valid report came within this long (sensor_presence.hpp)
  int bus_join_ms = 4000;    // slam_bus_join_ms: stop() waits this long for the IMU's and the time-of-flight reader's threads, then leaves them (slam_app.hpp)
  bool tof_read = false;   // slam_tof_read: roverslam reads the real sensor itself (tof_read_loop.hpp, rover-bot#228)
  std::string tof_dev;     // slam_tof_dev
  int tof_hz = 5;          // slam_tof_hz
  bool sim_true_pose = false;
  // TWIN ONLY: --rehearse-real-profile lets simulated sensors run with the REAL rover's odometry constants (slam_odom_profile = rover):
  // a rehearsal of the real rover's filter in closed loop (docs/2026-12-07-lab-rehearsal.md). Refused without simulated sensors.
  bool rehearse_real = false;
  // With --rehearse-real-profile: the floor scale (thousandths) the TWIN's floor needs. The real profile's 2100 is the carpet's, which would
  // over-read the twin's floor by about 2. Measured on the twin (docs/2026-12-08-pose-corrections.md section 0): a scripted 2 m leg reads 0.71 of
  // the true metres raw (so 1.4 for the leg), but over whole exploring runs the filter at 1.0 reads 1.09 of the true path (mean of eight seeds)
  // and at 1.4 reads 1.38: the exploring runs are what a rehearsal is for, so 1.0.
  int rehearse_floor_scale_permille = 1000;
};

const char* const kUsage =
    "usage: roverslam [--record DIR] [--seconds N] [options]\n"
    "       roverslam --version | --help\n"
    "Takes in the camera's frames, the IMU's reports and the rover's State and commands, each with its\n"
    "boot-clock time, runs the odometry filter and publishes its pose on the bus (robot/<id>/pose, once for\n"
    "each frame). With --record it also records what it took in (every frame as received, no re-encoding).\n"
    "Only one roverslam may use the IMU: the service holds it (make slam-record stops the service first).\n"
    "\n"
    "  --record DIR        write a recording of the whole process to DIR (created; it must not hold one)\n"
    "  --no-record         record nothing, even if slam_record_dir is set in /etc/rover.conf\n"
    "                      (slam_record_dir records each exploring run, and only that, into a directory of its own under it;\n"
    "                      slam_record_keep_mb is the budget; --record replaces it)\n"
    "  --seconds N         stop after N seconds (default: until SIGINT or SIGTERM)\n"
    "  --url URL           the camera's stream (default http://127.0.0.1:<stream_port>/mast.mjpg)\n"
    "  --no-decode         do not decode frames (the core sees none): recording only\n"
    "  --no-frontend       decode frames but do not track them (the camera front end is off)\n"
    "  --cv-threads N      OpenCV's threads (default slam_cv_threads, 2; 0 = the calling thread alone)\n"
    "  --no-imu            no IMU\n"
    "  --imu-dev PATH      the IMU's I2C device (default slam_imu_dev, /dev/i2c-3)\n"
    "  --imu-addr N        its address (default slam_imu_addr, 0x4B)\n"
    "  --imu-rate HZ       the three reports' rate (default slam_imu_hz, 100); 0 = no IMU\n"
    "  --imu-grv-rate HZ, --imu-gyro-rate HZ, --imu-accel-rate HZ   one report's rate (0 turns it off)\n"
    "  --imu-poll-ms MS    the IMU poll period (default slam_imu_poll_ms, 4; never above the report interval)\n"
    "  --imu-keep          leave the IMU's reports on at the end\n"
    "  --no-bus            no State or commands from the bus (and so no pose published)\n"
    "  --no-rec-publish    do not publish the record (rec/events, rec/frames, rec/table/*, rec/run); the files are as before\n"
    "  --no-pose           do not publish the pose\n"
    "  --no-map            do not run the sonar mapper (no map/tiles, and the pose's map_id stays empty)\n"
    "  --floor             the camera's floor in the map too (floor_layer.hpp): four frames a second, followed up the image, put in the map\n"
    "                      beside the sonar's (default: off; --no-floor says so)\n"
    "  --range-sensor sonar|none|tof   what stops the explorer (default slam_range_sensor, auto: none on the real rover, whose sonar\n"
    "                      burned on 2026-12-07, and sonar on the twin and on simulated sensors). none: the rover has no range sensor and\n"
    "                      the camera is it (camera_stop.hpp: stop at 0.62 m, 0.10 m/s at most, a leg ends when the camera has not\n"
    "                      vouched for the way for 0.30 m). It turns the camera's floor on (whatever --floor says), needs the map and a\n"
    "                      JPEG decoder (else roverslam refuses to start), and uses the measured camera (slam_cam_mount = pan)\n"
    "  --explore-director onboard|external   who chooses the frontier to go to next (default slam_explore_director): external offers the\n"
    "                      frontiers to robo-control's explore director and stands up to slam_director_wait_ms for its choice\n"
    "  --explore-rank nearest|gain   the own rule's ranking (default slam_explore_rank): the cheapest way, or the cost less the unseen floor a look shows\n"
    "  --map-id ID         the map's id on the bus (default map-<UTC date>-<time> at start); with --continue-map, the saved map to go on with\n"
    "  --new-map           start a new map (slam_map_start = new); the saved maps stay as they are on disk\n"
    "  --continue-map      go on with the newest saved map (slam_map_start = continue), whatever the view says: it takes the rover to be where that\n"
    "                      map last had it. Every pose then carries MAP_UNVERIFIED until the first frame at rest agrees with the saved one, a home\n"
    "                      fix measures the pose, or the operator confirms it.\n"
    "                      The default (slam_map_start = verified): continue the newest saved map when the first frame at rest agrees with the\n"
    "                      one saved with its newest revision (at a clean shutdown, or when the rover settled after a run: a power cut since\n"
    "                      raises the pose's sd and uses the tight bound), or, on a map begun on the home marker, when the marker is found\n"
    "                      in the first 20 s; else a NEW map, saying which check failed (docs/slam.md, \"The start rule\").\n"
    "  --maps-dir DIR      where maps are saved (default slam_maps_dir, /var/lib/rover/maps)\n"
    "  --corrections       match each new station against the earlier ones (keyframes' ORB features, the sonar sweeps as a veto), solve the\n"
    "                      station graph, move what was drawn with the stations it was drawn from (slam_corrections_redraw: reanchor, sweeps\n"
    "                      or none) and move map_pose (live_correction.hpp; needs keyframes; default: off; --no-corrections says so)\n"
    "  --pose-fix MODE     with --corrections: off (default), shadow (the gate is evaluated and traced, nothing is used) or on: an accepted\n"
    "                      heading-only match that passes the gate (corrector.hpp FixGateConfig) is a place fix: the map frame moves, the filter's\n"
    "                      covariance falls (UNCERTAIN and LOST clear when it falls enough), a refusal is counted with its reason\n"
    "  --corrections-trace FILE  with --corrections: a CSV of every station and candidate pair, with the matcher's and the gate's verdict\n"
    "  --home-marker MODE  off, watch or fix (default slam_home_marker, auto: fix on the real rover, off on the twin and on simulated sensors).\n"
    "                      fix: a NEW map's origin is the home marker, the yellow triangle on the floor, and sharp finds that agree and pass the\n"
    "                      gate move the map frame when the rover stands; watch: the same, every find and every fix that WOULD be applied is\n"
    "                      recorded and nothing is applied; off: no detector. A saved map keeps what it was made with. The detector and fix\n"
    "                      (docs/2026-12-09-home-fix.md) run only on a map whose origin is the marker; with the corrector the sighting is an\n"
    "                      anchor of its pose graph and the frame moves once (docs/2026-12-10-landmark-matching-real.md)\n"
    "  --corrections-mode MODE  off, shadow or on (default slam_corrections, auto: shadow on the real rover, off on the twin): shadow matches\n"
    "                      and records what the correction WOULD be (corrections.csv) and applies nothing; --corrections is on, --no-corrections off\n"
    "  --no-save           save nothing (stations are still found and announced, no keyframes are kept)\n"
    "  --no-keep           no stations, no keyframes, no saved map\n"
    "  --no-keyframes      stations and the saved map, but no keyframes (no ORB, no HTTP)\n"
    "  --http-port N       the keyframes' JPEGs over HTTP on this port (default slam_http_port, 8081; 0 = no keyframes)\n"
    "  --keyframe-host H   the host in a keyframe's URL (default slam_keyframe_host, else <this machine's name>.local)\n"
    "  --map-full S        publish the whole map every S seconds (default 60; the schema's)\n"
    "  --map-dump DIR      at the end write the map's tiles to DIR in slam-replay --map's files (a debugging dump)\n"
    "  --require-bus       exit 1 at once when the bus session cannot be opened (the service's setting)\n"
    "  --robot-id ID       the robot's id on the bus (default rover)\n"
    "  --bus-connect EP    zenoh endpoint to connect to (default tcp/127.0.0.1:7447, roverd's; the\n"
    "                      environment's ROBO_ZENOH_CONNECT wins)\n"
    "  --explore           EXPLORE: take control of the robot as an agent (only when it is free) and drive it round the room by\n"
    "                      itself, stop-and-sweep, until nothing reachable is left to see or a limit is reached; then HOME and\n"
    "                      RELEASE. Starts a run at once; without it the explore service is idle and the console's Map tab\n"
    "                      starts and stops runs (never switched on by a setting). A person taking control or pressing\n"
    "                      Stop ends it at once. Needs the bus and the map. THE ROVER MOVES: a person must be there.\n"
    "  --explore-box X0,Y0,X1,Y1   the area, metres in the map frame (origin where the rover started, x ahead, y left):\n"
    "                      nothing outside it is planned, and the rover keeps 0.1 m inside its edge. Default (and the setting\n"
    "                      slam_explore_box = none): no box, the whole map; a run the console starts with no box asked gets this one,\n"
    "                      widened to hold the rover and the map. Standalone --explore with no box: -3,-3,3,3\n"
    "  --off-limits TEXT   rectangles in the map frame the rover must not drive over (cables under a desk, a loose board): each\n"
    "                      x0,y0,x1,y1 in metres, the rectangles separated by ';', for example 1.2,-0.5,2.0,0.4;-0.3,0.8,0.5,1.5.\n"
    "                      The corners go in either order (x0 > x1 is swapped into order), each side is at least 0.02 m, at most\n"
    "                      64 rectangles, and the text may end with ';'. Default slam_off_limits (empty: none). Paths, goals and\n"
    "                      legs keep the planner's clearance (0.18 m) from them; started inside one, the rover leaves by the\n"
    "                      shortest way out and keeps out from then on\n"
    "  --explore-time S    the run's time limit (default 600)\n"
    "  --explore-path M    the run's distance limit, metres of path (default 40)\n"
    "  --explore-speed V   the cruise speed, m/s (default 0.15; the creep is 0.06)\n"
    "  --camera-stop near|far  camera range only: near drives on floor certified earlier up to --rest-gap from the nearest remembered foot (default\n"
    "                      slam_camera_stop); far is the old stop, 0.62 m from the lens plus the run-on (docs/2026-12-09-close-approach.md)\n"
    "  --rest-gap MM       where the rover rests from the object, 0 to 100 (default slam_rest_gap_mm 80; over 100 is refused: the owner's limit)\n"
    "  --body-half MM, --body-margin MM, --body-front MM   the body's widest half-width, the margin kept beside it, its front ahead of the axle\n"
    "                      (defaults slam_body_half_mm 83, slam_body_margin_mm 17, slam_body_front_mm 100; the twin's chassis is 100)\n"
    "  --explore-leg M     the longest leg, metres (default 1.0)\n"
    "  --explore-fwd-look N  camera range only: up to N forward looks (no sweep of the head) in a row after a leg driven to its end\n"
    "                      with the camera vouching (default 0: always sweep; see docs/2026-12-08-camera-explore-rate.md)\n"
    "  --explore-stop-aborts 0|1  camera range only: a camera stop counts toward \"no leg could be driven\" (default 1; 0 drove to 2 cm of a wall on the twin)\n"
    "  --explore-roll 0|1  camera range only: a leg that is about to end and whose way goes on straight is carried on, with no station (default 0)\n"
    "  --explore-look-giveup N  camera range only: a frontier is given up at the Nth look at it from the same place (default 2)\n"
    "  --explore-look-sweep DEG  camera range only: the head's half-sweep when looking at a frontier the rover has faced (default 30; 0: as any station)\n"
    "  --explore-retry N   camera range only: passes that forget the frontiers given up and try them again before the run ends (default 1)\n"
    "  --explore-fast-start 0|1  camera range only: a camera stop with under 12 cm travelled does not back off or sweep, it plans again (default 1;\n"
    "                      docs/2026-12-09-camera-stops-real.md)\n"
    "  --explore-second-looks N  camera range only: \"no leg could be driven\" is put off N times for a second look, the stops forgotten (default 1)\n"
    "  --explore-first-leg DEG,M   TWIN TESTS: the first leg is M metres at DEG degrees (the map's frame), not the planner's choice\n"
    "  --explore-blind N   when the camera has lost track and does not recover, go on N legs on the wheels alone at\n"
    "                      the creep (default 0: the run ends; for the twin's blank walls, not for the real rover)\n"
    "  --explore-gyro-hold 0|1   stop the wheels while the gyro is away and drive on when it is back (default 1)\n"
    "  --explore-gyro-max-away X the run ends when the gyro was away over this share (0 to 1) of the last 40 s of wanted driving (judged after 20 s of it)\n"
    "                      (default 0.85; 0: no limit)\n"
    "  --sim-sensors FILE  TWIN ONLY: the twin's simulated gyro from FILE (sim/rover_twin.py --sim-sensors); needs\n"
    "                      slam_odom_profile = twin and --no-imu, refused otherwise\n"
    "  --sim-tof FILE      TWIN ONLY: the twin's time-of-flight frames from FILE (sim/rover_twin.py --sim-tof); with --range-sensor tof or\n"
    "                      auto they are the sensor's (tof_stop.hpp: the stop for what it sees; the camera's rules stay in force)\n"
    "  --sim-imu-hang S    TWIN ONLY, a test of a hung I2C bus: the IMU is a simulated hub (no device is opened) that answers until S seconds\n"
    "                      after the first run begins, then every call on its bus blocks for ever, as with its clock line held low (no run:\n"
    "                      never). Needs slam_odom_profile = twin and the IMU on, not with --sim-sensors\n"
    "  --sim-true-pose     TWIN ONLY, with --sim-sensors: the pose is the twin's true pose, not the filter's\n"
    "  --rehearse-real-profile  TWIN ONLY, with --sim-sensors and --no-imu: run the simulated sensors with the REAL rover's odometry\n"
    "                      constants (slam_odom_profile = rover, the default; refused with twin), to rehearse the real filter in closed\n"
    "                      loop. Never on the rover: it needs the simulated sensors' file. docs/2026-12-07-lab-rehearsal.md\n"
    "                      The floor scale is the TWIN floor's (1000, measured over exploring runs; a scripted leg says 1400), not the carpet's\n"
    "                      slam_floor_scale_permille (2100), which would over-read the twin's floor by about 2; docs/2026-12-08-pose-corrections.md\n"
    "  --rehearse-floor-scale-permille N  with --rehearse-real-profile: another floor scale for the twin's floor, 300 to 3000 (default 1000)\n"
    "  --explore-exit      roverslam ends when the exploring run does\n"
    "  --explore-trace F   a CSV of the run, 10 rows a second, in F\n"
    "  --status S          print a status line every S seconds (default 10; 0 = never)\n"
    "  --quiet             print nothing but errors and the final summary\n"
    "Exit status: 0 ran; 1 could not start (the bus with --require-bus, the IMU taken by another process); 2 usage;\n"
    "4 the recording failed (disk full or gone).\n";

bool to_double(const char* s, double* out) {
  char* end = nullptr;
  *out = std::strtod(s, &end);
  return end != s && *end == '\0' && *out >= 0 && *out < 1e9;
}

bool to_us(const char* s, std::uint32_t* us) {
  double hz;
  if (!to_double(s, &hz)) return false;
  if (hz == 0) {
    *us = 0;
    return true;
  }
  if (hz > 1000) return false;
  *us = static_cast<std::uint32_t>(std::lround(1e6 / hz));
  return true;
}

// The off-limits rectangles from their text (roverslam's --off-limits and the setting slam_off_limits: the same list, read the same
// way). A malformed value is a start-up error that names the option or the key, reported as --explore-box's are: the usage, exit 2.
bool read_off_limits(const char* text, const char* from, Options* o) {
  char why[200];
  if (parse_off_limits(text, &o->explore_cfg.off_limits, why, sizeof why)) {
    o->off_limits_text = text;
    return true;
  }
  std::fprintf(stderr, "roverslam: %s = %s: %s\n", from, text, why);
  return false;
}

// Fills o from the arguments over the settings in conf; false (a usage error) when an argument is
// wrong.
bool parse(int argc, char** argv, const rover_conf::Conf& conf, Options* o) {
  o->url = conf.at("slam_stream_url");
  if (o->url.empty()) o->url = "http://127.0.0.1:" + conf.at("stream_port") + "/mast.mjpg";
  o->imu_dev = conf.at("slam_imu_dev");
  o->imu_addr = std::stoi(conf.at("slam_imu_addr"));
  o->poll_ms = std::stoi(conf.at("slam_imu_poll_ms"));
  o->cv_threads = std::stoi(conf.at("slam_cv_threads"));
  o->pan_tau_ms = std::stoi(conf.at("slam_pan_tau_ms"));
  o->maps_dir = conf.at("slam_maps_dir");
  o->http_port = std::stoi(conf.at("slam_http_port"));
  o->keyframe_host = conf.at("slam_keyframe_host");
  o->map_start = conf.at("slam_map_start");
  o->continue_map = o->map_start == "continue";
  o->range_setting = conf.at("slam_range_sensor");
  o->tof_flip_cols = conf.at("slam_tof_flip_cols") == "1";
  o->tof_flip_rows = conf.at("slam_tof_flip_rows") == "1";
  o->require_imu = conf.at("slam_require_imu") == "on";
  o->imu_window_ms = std::stoi(conf.at("slam_imu_window_ms"));
  o->bus_join_ms = std::stoi(conf.at("slam_bus_join_ms"));
  o->tof_read = conf.at("slam_tof_read") == "on";
  o->tof_dev = conf.at("slam_tof_dev");
  o->tof_hz = std::stoi(conf.at("slam_tof_hz"));
  o->near_stop = conf.at("slam_camera_stop") != "far";
  o->floor_v2 = conf.at("slam_floor_model") == "v2";
  o->floor_seam = conf.at("slam_floor_seam");
  o->strip_seen = conf.at("slam_start_strip") == "seen";
  o->start_creep = conf.at("slam_start_creep") == "on";
  o->start_floor_only = conf.at("slam_start_learn") == "floor";
  o->tilt_mode = conf.at("slam_tilt_stop");
  o->rest_gap_mm = std::stoi(conf.at("slam_rest_gap_mm"));
  o->body_half_mm = std::stoi(conf.at("slam_body_half_mm"));
  o->body_margin_mm = std::stoi(conf.at("slam_body_margin_mm"));
  o->body_front_mm = std::stoi(conf.at("slam_body_front_mm"));
  o->camera_view_hz = conf.at("slam_camera_view") == "off" ? 0 : std::stoi(conf.at("slam_camera_view_hz"));
  o->home_setting = conf.at("slam_home_marker");
  o->corrections_setting = conf.at("slam_corrections");
  o->corrections_redraw = conf.at("slam_corrections_redraw");
  o->home_rate_dhz = std::stoi(conf.at("slam_home_rate_decihz"));
  o->home_finds = std::stoi(conf.at("slam_home_finds"));
  o->home_window_ms = std::stoi(conf.at("slam_home_window_ms"));
  o->home_point_finds = std::stoi(conf.at("slam_home_point_finds"));
  o->home_cap_mm = std::stoi(conf.at("slam_home_gate_cap_mm"));
  o->home_guard_base_mm = std::stoi(conf.at("slam_home_guard_base_mm"));
  o->home_guard_per_m_mm = std::stoi(conf.at("slam_home_guard_per_m_mm"));
  o->home_size_prior_mm = std::stoi(conf.at("slam_home_size_prior_mm"));
  o->home_speed_mmps = std::stoi(conf.at("slam_home_max_speed_mmps"));
  o->home_turn_dps = std::stoi(conf.at("slam_home_max_turn_dps"));
  o->view_keyframes = conf.at("slam_view_keyframes") != "0";
  o->view_d_mm = std::stoi(conf.at("slam_view_d_mm"));
  o->view_deg = std::stoi(conf.at("slam_view_deg"));
  o->view_gap_ms = std::stoi(conf.at("slam_view_gap_ms"));
  if (!read_off_limits(conf.at("slam_off_limits").c_str(), "slam_off_limits", o)) return false;
  // Where next, and who says (rover-bot#148): the settings; --explore-director and --explore-rank override
  o->explore_cfg.director = conf.at("slam_explore_director") == "external" ? kDirectorExternal : kDirectorOnboard;
  o->explore_cfg.rank_gain = conf.at("slam_explore_rank") == "gain";
  o->explore_cfg.director_wait_s = std::stod(conf.at("slam_director_wait_ms")) / 1000.0;
  o->explore_cfg.director_first_wait_s = std::stod(conf.at("slam_director_first_wait_ms")) / 1000.0;
  o->explore_cfg.offer_max = std::stoi(conf.at("slam_offer_max"));
  o->explore_cfg.gain_range_m = std::stod(conf.at("slam_gain_range_mm")) / 1000.0;
  o->explore_cfg.rank_gain_weight = std::stod(conf.at("slam_gain_weight_permille")) / 1000.0;
  o->explore_cfg.box_margin_m = std::stod(conf.at("slam_explore_box_margin_mm")) / 1000.0;
  {  // the default box of a run that is asked for none (rover-bot#193): "none" is no box (the whole map); --explore-box overrides
    double b[4];
    if (rover_conf::explore_box_setting(conf.at("slam_explore_box"), b) == 2) {
      o->explore_cfg.box_x0 = b[0];
      o->explore_cfg.box_y0 = b[1];
      o->explore_cfg.box_x1 = b[2];
      o->explore_cfg.box_y1 = b[3];
      o->explore_cfg.default_box = true;
    }
  }
  // Go home (rover-bot#149)
  o->explore_cfg.return_home = conf.at("slam_explore_return_home") == "1";
  o->explore_cfg.match_look.enabled = conf.at("slam_explore_match_look") == "1";  // the match look (rover-bot#45 Next 2)
  o->explore_cfg.return_home_s = std::stod(conf.at("slam_home_return_s"));
  o->explore_cfg.home_stage_m = std::stod(conf.at("slam_home_stage_mm")) / 1000.0;  // 0: the mount's, set where the geometry is known (below)
  o->explore_cfg.home_near_m = std::stod(conf.at("slam_home_near_mm")) / 1000.0;
  o->explore_cfg.home_search_pivots = std::stoi(conf.at("slam_home_search_pivots"));
  o->explore_cfg.home_search_s = std::stod(conf.at("slam_home_search_s"));
  o->explore_cfg.home_retrace = conf.at("slam_home_retrace") == "1";
  // the twin's stand-in for a floor the model cannot describe: only with the twin's odometry profile (the rover never has it)
  if (conf.at("slam_odom_profile") == "twin") o->explore_cfg.twin_nofloor_beyond_m = std::stod(conf.at("slam_twin_nofloor_beyond_mm")) / 1000.0;
  std::uint32_t all_us = 0;
  to_us(conf.at("slam_imu_hz").c_str(), &all_us);
  o->grv_us = o->gyro_us = o->accel_us = all_us;
  bool no_imu = false;
  for (int i = 1; i < argc; ++i) {
    const std::string_view a = argv[i];
    const auto val = [&]() -> const char* { return i + 1 < argc ? argv[++i] : nullptr; };
    if (a == "--no-decode") {
      o->decode = false;
    } else if (a == "--no-frontend") {
      o->frontend = false;
    } else if (a == "--cv-threads") {
      const char* v = val();
      double d;
      if (v == nullptr || !to_double(v, &d) || d > 4) return false;
      o->cv_threads = static_cast<int>(d);
    } else if (a == "--no-imu") {
      no_imu = true;
    } else if (a == "--no-bus") {
      o->bus = false;
    } else if (a == "--no-rec-publish") {
      o->rec_publish = false;
    } else if (a == "--no-pose") {
      o->pose = false;
    } else if (a == "--no-map") {
      o->map = false;
    } else if (a == "--floor") {
      o->floor = true;
    } else if (a == "--no-floor") {
      o->floor = false;
    } else if (a == "--range-sensor") {
      const char* v = val();
      if (v == nullptr || (std::string_view(v) != "sonar" && std::string_view(v) != "none" && std::string_view(v) != "tof")) return false;
      o->range_flag = v;
    } else if (a == "--explore-director") {
      const char* v = val();
      if (v == nullptr || (std::string_view(v) != "onboard" && std::string_view(v) != "external")) return false;
      o->explore_cfg.director = std::string_view(v) == "external" ? kDirectorExternal : kDirectorOnboard;
    } else if (a == "--explore-rank") {
      const char* v = val();
      if (v == nullptr || (std::string_view(v) != "nearest" && std::string_view(v) != "gain")) return false;
      o->explore_cfg.rank_gain = std::string_view(v) == "gain";
    } else if (a == "--camera-stop") {
      const char* v = val();
      if (v == nullptr || (std::string_view(v) != "near" && std::string_view(v) != "far")) return false;
      o->near_stop = std::string_view(v) == "near";
    } else if (a == "--rest-gap" || a == "--body-half" || a == "--body-margin" || a == "--body-front") {
      const char* v = val();
      double d;
      if (v == nullptr || !to_double(v, &d) || d < 0 || d > 300) return false;
      int* dst = &o->rest_gap_mm;
      if (a == "--body-half") dst = &o->body_half_mm;
      else if (a == "--body-margin") dst = &o->body_margin_mm;
      else if (a == "--body-front") dst = &o->body_front_mm;
      else if (d > rover::slam::kMaxRestGapM * 1000.0) return false;  // the owner's limit: at rest no more than 10 cm from the object
      *dst = static_cast<int>(d);
    } else if (a == "--sim-tof") {
      const char* v = val();
      if (v == nullptr || *v == '\0') return false;
      o->sim_tof = v;
    } else if (a == "--new-map") {
      o->continue_map = false;
      o->map_start = "new";
    } else if (a == "--continue-map") {
      o->continue_map = true;
      o->map_start = "continue";
    } else if (a == "--corrections") {
      o->corrections_flag = "on";
    } else if (a == "--no-corrections") {
      o->corrections_flag = "off";
    } else if (a == "--corrections-mode") {
      const char* v = val();
      if (v == nullptr || (std::string_view(v) != "off" && std::string_view(v) != "shadow" && std::string_view(v) != "on")) return false;
      o->corrections_flag = v;
    } else if (a == "--no-save") {
      o->maps_dir.clear();
    } else if (a == "--no-keep") {
      o->keep = false;
    } else if (a == "--no-keyframes") {
      o->keyframes = false;
    } else if (a == "--http-port") {
      const char* v = val();
      double d;
      if (v == nullptr || !to_double(v, &d) || d > 65535) return false;
      o->http_port = static_cast<int>(d);
    } else if (a == "--home-marker") {
      const char* v = val();
      if (v == nullptr || (std::string_view(v) != "off" && std::string_view(v) != "watch" && std::string_view(v) != "fix")) return false;
      o->home_flag = v;
    } else if (a == "--pose-fix") {
      const char* v = val();
      if (v == nullptr || (std::string_view(v) != "off" && std::string_view(v) != "shadow" && std::string_view(v) != "on")) return false;
      o->pose_fix = v;
    } else if (a == "--keyframe-host" || a == "--maps-dir" || a == "--corrections-trace") {
      const char* v = val();
      if (v == nullptr || *v == '\0') return false;
      if (a == "--maps-dir") o->maps_dir = v;
      else if (a == "--corrections-trace") o->corrections_trace = v;
      else o->keyframe_host = v;
    } else if (a == "--map-full") {
      const char* v = val();
      double d;
      if (v == nullptr || !to_double(v, &d) || d < 1) return false;
      o->map_full_s = d;
    } else if (a == "--explore") {
      o->explore = true;
    } else if (a == "--sim-true-pose") {
      o->sim_true_pose = true;
    } else if (a == "--rehearse-real-profile") {
      o->rehearse_real = true;
    } else if (a == "--rehearse-floor-scale-permille") {
      const char* v = val();
      double d = 0;
      if (v == nullptr || !to_double(v, &d) || d < 300 || d > 3000) return false;
      o->rehearse_floor_scale_permille = static_cast<int>(d);
    } else if (a == "--sim-sensors") {
      const char* v = val();
      if (v == nullptr || *v == '\0') return false;
      o->sim_sensors = v;
    } else if (a == "--sim-imu-hang") {
      const char* v = val();
      double d = 0;
      if (v == nullptr || !to_double(v, &d) || d < 0 || d > 3600) return false;
      o->sim_imu_hang_s = d;
    } else if (a == "--explore-exit") {
      o->explore_exit = true;
    } else if (a == "--explore-trace") {
      const char* v = val();
      if (v == nullptr || *v == '\0') return false;
      o->explore_trace = v;
    } else if (a == "--explore-box") {
      const char* v = val();
      double b[4];
      char* end = nullptr;
      if (v == nullptr) return false;
      const char* p = v;
      for (int k = 0; k < 4; ++k) {
        b[k] = std::strtod(p, &end);
        if (end == p || (k < 3 && *end != ',') || (k == 3 && *end != '\0') || std::fabs(b[k]) > 50) return false;
        p = end + 1;
      }
      if (!(b[2] - b[0] >= 1.0 && b[3] - b[1] >= 1.0 && b[2] - b[0] <= 10.0 && b[3] - b[1] <= 10.0)) return false;
      o->explore_cfg.box_x0 = b[0];
      o->explore_cfg.box_y0 = b[1];
      o->explore_cfg.box_x1 = b[2];
      o->explore_cfg.box_y1 = b[3];
      o->explore_cfg.default_box = true;
    } else if (a == "--off-limits") {
      const char* v = val();
      if (v == nullptr || !read_off_limits(v, "--off-limits", o)) return false;
    } else if (a == "--explore-time" || a == "--explore-path" || a == "--explore-speed" || a == "--explore-leg") {
      const char* v = val();
      double d;
      if (v == nullptr || !to_double(v, &d)) return false;
      if (a == "--explore-time") {
        if (d < 1) return false;
        o->explore_cfg.max_run_s = d;
      } else if (a == "--explore-path") {
        if (d < 0.1) return false;
        o->explore_cfg.max_path_m = d;
      } else if (a == "--explore-speed") {
        if (d < 0.03 || d > 0.4) return false;
        o->explore_cfg.cruise_mps = d;
      } else {
        if (d < 0.1 || d > 3) return false;
        o->explore_cfg.leg_max_m = d;
      }
    } else if (a == "--explore-fwd-look" || a == "--explore-retry" || a == "--explore-stop-aborts" || a == "--explore-roll" ||
               a == "--explore-look-giveup" || a == "--explore-look-sweep" || a == "--explore-fast-start" || a == "--explore-second-looks") {
      const char* v = val();
      double d;
      if (v == nullptr || !to_double(v, &d) || d < 0 || d > 90) return false;
      int* dst = &o->stop_aborts;
      if (a == "--explore-fwd-look") dst = &o->fwd_look;
      else if (a == "--explore-retry") dst = &o->retry_passes;
      else if (a == "--explore-roll") dst = &o->roll;
      else if (a == "--explore-look-giveup") dst = &o->look_giveup;
      else if (a == "--explore-look-sweep") dst = &o->look_sweep;
      else if (a == "--explore-fast-start") dst = &o->fast_start;
      else if (a == "--explore-second-looks") dst = &o->second_looks;
      *dst = static_cast<int>(d);
    } else if (a == "--explore-first-leg") {
      const char* v = val();
      char* end = nullptr;
      if (v == nullptr) return false;
      const double deg = std::strtod(v, &end);
      if (end == v || *end != ',' || std::fabs(deg) > 360) return false;
      double m;
      if (!to_double(end + 1, &m) || m < 0.1 || m > 3) return false;
      o->explore_cfg.first_leg_heading_rad = deg * 3.14159265358979323846 / 180.0;
      o->explore_cfg.first_leg_m = m;
    } else if (a == "--explore-blind") {
      const char* v = val();
      double d;
      if (v == nullptr || !to_double(v, &d) || d < 0 || d > 20) return false;
      o->explore_cfg.max_blind_legs = static_cast<int>(d);
    } else if (a == "--explore-gyro-hold") {
      const char* v = val();
      double d;
      if (v == nullptr || !to_double(v, &d) || (d != 0 && d != 1)) return false;
      o->explore_cfg.gyro_hold = d != 0;
    } else if (a == "--explore-gyro-max-away") {
      const char* v = val();
      double d;
      if (v == nullptr || !to_double(v, &d) || d < 0 || d > 1) return false;
      o->explore_cfg.gyro_max_away = d;
    } else if (a == "--require-bus") {
      o->require_bus = true;
    } else if (a == "--no-record") {
      o->no_record = true;
    } else if (a == "--imu-keep") {
      o->keep_imu = true;
    } else if (a == "--quiet") {
      o->quiet = true;
    } else if (a == "--record" || a == "--url" || a == "--imu-dev" || a == "--robot-id" || a == "--bus-connect" ||
               a == "--map-id" || a == "--map-dump") {
      const char* v = val();
      if (v == nullptr || *v == '\0') return false;
      if (a == "--map-id") {
        if (!valid_map_id(v)) return false;
        o->map_id = v;
        o->map_id_given = true;
      } else if (a == "--map-dump") {
        o->map_dump = v;
      } else if (a == "--record") o->record = v;
      else if (a == "--url") o->url = v;
      else if (a == "--imu-dev") o->imu_dev = v;
      else if (a == "--robot-id") o->robot_id = v;
      else o->connect = v;
    } else if (a == "--seconds" || a == "--status" || a == "--imu-poll-ms") {
      const char* v = val();
      double d;
      if (v == nullptr || !to_double(v, &d)) return false;
      if (a == "--seconds") o->seconds = d;
      else if (a == "--status") o->status_s = d;
      else if (d < 0.2) return false;
      else o->poll_ms = d;
    } else if (a == "--imu-addr") {
      const char* v = val();
      if (v == nullptr) return false;
      char* end = nullptr;
      const long n = std::strtol(v, &end, 0);
      if (end == v || *end != '\0' || n < 0x08 || n > 0x77) return false;
      if (n == 0x68) {
        std::fputs("roverslam: 0x68 is the board's clock chip, owned by the kernel: refused\n", stderr);
        return false;
      }
      o->imu_addr = static_cast<int>(n);
    } else if (a == "--imu-rate" || a == "--imu-grv-rate" || a == "--imu-gyro-rate" || a == "--imu-accel-rate") {
      const char* v = val();
      std::uint32_t us;
      if (v == nullptr || !to_us(v, &us)) return false;
      if (a == "--imu-rate") {
        o->grv_us = o->gyro_us = o->accel_us = us;
      } else if (a == "--imu-grv-rate") {
        o->grv_us = us;
      } else if (a == "--imu-gyro-rate") {
        o->gyro_us = us;
      } else {
        o->accel_us = us;
      }
    } else {
      return false;
    }
  }
  // An IMU is wanted when some report has a rate, unless --no-imu said otherwise.
  o->imu = !no_imu && (o->grv_us != 0 || o->gyro_us != 0 || o->accel_us != 0);
  return true;
}

// "20261206-134501" in UTC, for a recording's directory name.
std::string stamp_utc() {
  const std::time_t t = std::time(nullptr);
  std::tm tm;
  gmtime_r(&t, &tm);
  char buf[32];
  std::strftime(buf, sizeof buf, "%Y%m%d-%H%M%S", &tm);
  return buf;
}

// A small text file's content ("" when absent), trailing newlines off.
std::string read_small_text(const std::string& path) {
  std::string s;
  if (std::FILE* f = std::fopen(path.c_str(), "r")) {
    char b[512];
    const std::size_t n = std::fread(b, 1, sizeof b - 1, f);
    std::fclose(f);
    s.assign(b, n);
  }
  while (!s.empty() && (s.back() == '\n' || s.back() == '\r')) s.pop_back();
  return s;
}

std::string hostname() {
  char buf[128] = {};
  if (gethostname(buf, sizeof buf - 1) != 0) return "";
  return buf;
}

}  // namespace

int main(int argc, char** argv) {
  for (int i = 1; i < argc; ++i) {
    const std::string_view a = argv[i];
    if (a == "--version") {
      std::printf("roverslam %s (turbojpeg %s, opencv %s, bus %s)\n", ROVERSLAM_VERSION,
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
                  "yes",
#else
                  "no",
#endif
#if defined(ROVERSLAM_HAVE_OPENCV)
                  "yes",
#else
                  "no",
#endif
#if defined(ROVERSLAM_HAVE_ZENOH)
                  "yes"
#else
                  "no"
#endif
      );
      return 0;
    }
    if (a == "-h" || a == "--help") {
      std::fputs(kUsage, stdout);
      return 0;
    }
  }
  const rover_conf::Conf conf = rover_conf::read("roverslam");
  Options o;
  if (!parse(argc, argv, conf, &o)) {
    std::fputs(kUsage, stderr);
    return 2;
  }
  if (const char* refusal = sim_imu_hang_refusal(o.sim_imu_hang_s >= 0, o.imu, !o.sim_sensors.empty(), conf.at("slam_odom_profile"))) {
    std::fprintf(stderr, "roverslam: %s\n", refusal);
    return 2;
  }
  if (const char* refusal = sim_sensors_refusal(!o.sim_sensors.empty(), o.sim_true_pose, o.rehearse_real, o.imu,
                                                conf.at("slam_odom_profile"))) {
    std::fprintf(stderr, "roverslam: %s\n", refusal);
    return 2;
  }
  // The range sensor: the real rover has none (rover_conf.hpp range_sensor_is_none says which of the setting, the flag and the profile decided).
  o.range_none = rover_conf::range_sensor_is_none(o.range_setting, o.range_flag, conf.at("slam_odom_profile") == "twin", !o.sim_sensors.empty(), &o.range_why);
  {  // The landmark corrector's mode (slam_corrections, --corrections-mode): on applies, shadow only records. The home fix stays on either way: its
     // sighting is then an anchor of the corrector's graph (station_keeper.hpp on_home_anchor), and the frame moves once.
    std::string why;
    const std::string cm = rover_conf::corrections_mode(o.corrections_setting, o.corrections_flag, conf.at("slam_odom_profile") == "twin", !o.sim_sensors.empty(), &why);
    o.corrections = cm != "off";
    o.corrections_shadow = cm == "shadow";
    std::fprintf(stderr, "roverslam: corrections: %s (%s)\n", cm.c_str(), why.c_str());
  }
  // The time-of-flight sensor beside the camera (rover-bot#143): the camera stays the floor sensor, so it is "none" for everything but the stop.
  o.tof = rover_conf::range_sensor_is_tof(o.range_setting, o.range_flag, !o.sim_tof.empty());
  if (o.tof) o.range_none = true;
  std::fprintf(stderr, "roverslam: range sensor: %s (%s)\n",
               o.tof ? "time-of-flight beside the camera (the camera's rules stay in force)" : o.range_none ? "none, the camera's floor boundary is the range" : "sonar",
               o.range_why.c_str());
  // The real sensor is read only when slam_tof_read says so (rover-bot#228): reading it is for seeing it (the console), using it is
  // slam_range_sensor = tof. The two are set apart so that the bench and a first floor run can show the sensor with the camera alone in charge.
  if (o.tof && o.sim_tof.empty() && !o.tof_read)
    std::fputs("roverslam: warning: slam_range_sensor = tof but nothing reads the sensor (slam_tof_read = off): the map gets no time-of-flight frames\n", stderr);
  if (o.tof_read && !o.sim_tof.empty()) {
    std::fputs("roverslam: slam_tof_read = on is ignored: --sim-tof gives the twin's frames (one producer of frames at a time)\n", stderr);
    o.tof_read = false;
  }
  if (o.rehearse_real) {
    std::fputs("roverslam: REHEARSAL: simulated sensors with the REAL rover's odometry profile (slam_odom_profile = rover); the twin's camera\n"
               "  geometry comes from the settings (docs/2026-12-07-lab-rehearsal.md). Not a run of the real rover.\n",
               stderr);
    std::fprintf(stderr, "roverslam: REHEARSAL: floor scale %d (the twin's floor, not the carpet's slam_floor_scale_permille)\n",
                 o.rehearse_floor_scale_permille);
  }
  // --record DIR records the whole process into DIR. slam_record_dir (the service's setting) records each exploring run, and only that,
  // into a directory of its own under it (run_recording.hpp); --record and --no-record each replace it.
  if (o.no_record) o.record.clear();
  const std::string runs_dir = o.record.empty() && !o.no_record ? conf.at("slam_record_dir") : std::string();

  StreamUrl url;
  std::string err;
  if (!parse_stream_url(o.url, &url, &err)) {
    std::fprintf(stderr, "roverslam: %s: %s\n", o.url.c_str(), err.c_str());
    return 2;
  }

  // Signals are blocked while the threads are made, so that they inherit the mask and only this thread
  // takes SIGINT and SIGTERM.
  sigset_t block, old;
  sigemptyset(&block);
  sigaddset(&block, SIGINT);
  sigaddset(&block, SIGTERM);
  pthread_sigmask(SIG_BLOCK, &block, &old);
  struct sigaction sa;
  std::memset(&sa, 0, sizeof sa);
  sa.sa_handler = on_signal;
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);
  signal(SIGPIPE, SIG_IGN);

  // The recording.
  RunWriter writer;  // the whole process's recording (--record), or one run's at a time (slam_record_dir)
  if (!o.record.empty()) {
    if (!writer.open_whole(o.record, err)) {
      std::fprintf(stderr, "roverslam: %s\n", err.c_str());
      return 1;
    }
  }
  const bool recording = !o.record.empty();

  // The decoder.
  GreyDecoder* decoder = nullptr;
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  TjDecoder tj;
  if (o.decode) {
    if (!tj.ok()) {
      std::fprintf(stderr, "roverslam: libturbojpeg could not be initialised\n");
      return 1;
    }
    decoder = &tj;
  }
#elif defined(ROVERSLAM_HAVE_LIBJPEG)
  LibjpegDecoder lj;  // the same library through its own API (jpeg_decoder.hpp): this machine has no turbojpeg.h
  if (o.decode) decoder = &lj;
#else
  if (o.decode) {
    std::fputs("roverslam: built without libturbojpeg: frames are recorded, not decoded (--no-decode)\n", stderr);
  }
#endif

  // The IMU.
  // The bus object is made on the heap: a call on a bus whose line is held low can block in the kernel for ever (rover-bot#240), and a helper
  // thread or the IMU's thread left behind in such a call must find its bus object alive when (if ever) it returns. A hung bus is therefore
  // leaked on purpose (release() below), never destroyed.
  std::unique_ptr<PiImuBus> imu_bus_owner(new PiImuBus);
  PiImuBus* imu = nullptr;
  DeviceLock imu_lock;  // held for the run: one reader of the IMU (single_owner.hpp: roverslam, imu_dump)
  std::string imu_status = "off";
  bool imu_bus_hung = false;
  const bool sim_imu = o.imu && o.sim_imu_hang_s >= 0;
  if (sim_imu) {  // TWIN ONLY (refused otherwise above): a simulated hub, no device, no device lock
    imu_bus_owner->simulate();  // (its hang is set in the main loop, once a run began)
    o.imu_dev = "the twin's simulated hub";
    std::fprintf(stderr, "roverslam: TWIN: the IMU is a simulated hub whose bus hangs for ever %.1f s after the first run begins (--sim-imu-hang)\n", o.sim_imu_hang_s);
  }
  if (o.imu) {
    // "Present" is the device ANSWERING, not its node opening: the open is made on a helper thread with a deadline (a hung bus must not hang the
    // start), and the answer is asked for below, once the reports are configured (probe_imu).
    std::pair<bool, int> opened(false, 0);
    const bool finished = BoundedCall<std::pair<bool, int>>::run(
        [bus = imu_bus_owner.get(), dev = o.imu_dev, addr = o.imu_addr]() {
          const bool ok = bus->open(dev.c_str(), addr);
          return std::make_pair(ok, ok ? 0 : errno);
        },
        3000000000, &opened);
    if (!finished) {
      g_abandoned_bus = imu_bus_owner.release();  // (leaked: see above)
      imu_bus_hung = true;
      imu_status = "absent: bus not answering (the open of " + o.imu_dev + " did not return in 3 s)";
      std::fprintf(stderr, "roverslam: warning: no IMU (%s)\n", imu_status.c_str());
    } else if (opened.first) {
      std::string lock_err;
      if (!sim_imu && !imu_lock.acquire(o.imu_dev, o.imu_addr, &lock_err)) {
        std::fprintf(stderr, "roverslam: %s\n", lock_err.c_str());
        return 1;
      }
      imu = imu_bus_owner.get();
      imu_status = "opened, not yet answered";  // (probe_imu below says whether it answers)
    } else {
      imu_status = std::string("unavailable: cannot open ") + o.imu_dev + " at " + std::to_string(o.imu_addr) + ": " +
                   std::strerror(opened.second);
      std::fprintf(stderr, "roverslam: warning: no IMU (%s)\n", imu_status.c_str());
    }
  }

  Parts parts;
  parts.url = url;
  parts.decoder = decoder;
  // No range sensor: the camera's geometry is the measured one whatever the setting says (the level model reads the floor 0.3 to 0.5 m
  // wrong at the distances the stop rule works at, docs/2026-12-07-camera-range.md).
  rover_conf::Conf core_conf = conf;
  if (o.range_none && o.sim_sensors.empty()) {  // (the twin's camera is level: its own geometry stands)
    if (conf.at("slam_cam_mount") != "pan")
      std::fputs("roverslam: slam_range_sensor = none: using the measured camera (slam_cam_mount = pan): the level model reads the floor 0.3 to 0.5 m wrong\n", stderr);
    core_conf["slam_cam_mount"] = "pan";
  }
  if (o.rehearse_real) core_conf["slam_floor_scale_permille"] = std::to_string(o.rehearse_floor_scale_permille);
  parts.core = core_config_from(core_conf);
  parts.core.tilt_on = o.tilt_mode != "off";  // the tilt watch (tilt_watch.hpp, slam_tilt_stop)
  // The removed Ping sonar's range in State is a sensor only with slam_range_sensor = sonar: with none or tof (o.range_none) the filter and the map ignore it
  // (rover-bot#240 gap 6; before, only the firmware's 999 kept it out).
  parts.core.use_state_range = !o.range_none;
  if (o.range_none) std::fputs("roverslam: the State's range (the removed sonar) is ignored: the range sensor is none or tof\n", stderr);
  parts.sim_sensors = o.sim_sensors;
  parts.sim_tof = o.sim_tof;
  parts.core.sim_true_pose = o.sim_true_pose;

  // The sonar map: made from the filter's poses and every State (map_service.hpp), on a thread of its own, and
  // published on the bus. It needs the bus (State is the sonar and the pan). Its id names the map on the bus:
  // a new run is a new map until the maps are saved and loaded (rover-bot#44).
  const bool map_on = o.map && o.bus;
  parts.map.enabled = map_on;
  parts.map.publish = map_on;
  parts.map.config = map_config_from(parts.core);
  parts.map.config.tof.enabled = o.tof && map_on;
  // What follows from where the camera and the sensor stand (mount_geometry.hpp, rover-bot#226): worked out once, here, from the settings.
  const MountGeometry mount_geo = MountGeometry::from(parts.core.camera, std::stoi(conf.at("stream_width")) / 2, std::stoi(conf.at("stream_height")) / 2);
  parts.map.config.tof.mount = tof_mount_from(conf, parts.core.camera);
  const TofDerived tof_geo = TofDerived::from(parts.map.config.tof.mount);
  follow_mount(mount_geo, &parts.map.config.floor);
  std::fprintf(stderr,
               "roverslam: mount: lens %.0f mm up, %.1f deg %s at pan 0, blind strip to %.2f m (the old mast's was 0.56), learning patch reached after %.2f m; "
               "sensor %.0f mm ahead of the pan axis, %.0f mm left, %.0f mm up, its lowest row on the floor %.2f to %.2f m\n",
               1000.0 * mount_geo.lens_height_m, std::fabs(mount_geo.pitch_down_deg), mount_geo.pitch_down_deg >= 0 ? "down" : "up", mount_geo.blind_far_m,
               mount_geo.drive_along_m(), 1000.0 * parts.map.config.tof.mount.ahead_m, 1000.0 * parts.map.config.tof.mount.left_m,
               1000.0 * parts.map.config.tof.mount.height_m, tof_geo.band.lo_m, tof_geo.band.hi_m);
  parts.map.camera_view_hz = map_on ? o.camera_view_hz : 0;  // (the layer must be on for it to have anything to say: slam_app.hpp)

  // The explore service (explore_service.hpp): there whenever there is the bus (it is a controller) and the map (it plans on it), and
  // idle until the console asks for a run (MapCommand). --explore starts a run at once, as it always did.
  if (o.explore && !map_on) {
    std::fputs("roverslam: --explore needs the bus and the map (no --no-bus, no --no-map)\n", stderr);
    return 2;
  }
  if (map_on) {
    parts.explore.enabled = true;
    parts.explore.start_now = o.explore;
    parts.explore.exit_when_done = o.explore_exit;
    parts.explore.config = o.explore_cfg;
    parts.explore.config.track_m = parts.core.odom.track_m;
    parts.explore.config.tilt_mode = o.tilt_mode == "stop" ? ExploreConfig::TiltMode::kStop
                                     : o.tilt_mode == "watch" ? ExploreConfig::TiltMode::kWatch : ExploreConfig::TiltMode::kOff;  // the tilt backstop and the push stop
    {  // what a deployed build does about contact, said once at start (the service log had no such line, 2026-12-11): the mode and the thresholds
      const TiltConfig tc;  // (the watch runs on its defaults: slam_lib.hpp builds TiltWatch with none)
      const ExploreConfig& ec = parts.explore.config;
      if (ec.tilt_mode == ExploreConfig::TiltMode::kOff) {
        std::fputs("roverslam: contact stops: tilt stop and push stop OFF (slam_tilt_stop = off)\n", stderr);
      } else {
        const bool act = ec.tilt_mode == ExploreConfig::TiltMode::kStop;
        std::fprintf(stderr,
                     "roverslam: contact stops (slam_tilt_stop = %s%s): tilt stop at %.1f deg held %.2f s (clears under %.1f deg for %.2f s); push stop at level %.2f "
                     "at %.1f V (scaled by the pack, %.1f to %.1f V: %.3f at 11.25 V) with under %.0f cm of new ground for %.1f s; after a back-off that moves "
                     "under %.0f cm and turns under %.0f deg: %s\n",
                     o.tilt_mode.c_str(), act ? "" : ", watch only: no action", tc.trip_deg, tc.hold_s, tc.clear_deg, tc.clear_hold_s, ec.stall_level, ec.stall_ref_v,
                     ec.stall_pack_min_v, ec.stall_pack_max_v, ec.stall_level * ec.stall_ref_v / 11.25, ec.stall_mark_m * 100.0, ec.stall_wait_s, ec.contact_moved_m * 100.0,
                     ec.contact_turned_deg,
                     !act ? "nothing (no contact stops)"
                          : ec.contact_escalate ? "a stronger back-off, a turned one, then the run ends (pinned)" : "nothing more (contact_escalate off)");
      }
    }
    parts.explore.config.camera_range = o.range_none;  // the camera is the range sensor (camera_stop.hpp)
    parts.explore.config.tof_range = o.tof;            // ... with the time-of-flight sensor's rules beside it (tof_stop.hpp)
    {  // Go home's distances follow the home detector's window for the mount; an explicit staging distance (slam_home_stage_mm not 0) is kept as set
      ExploreConfig& hc = parts.explore.config;
      if (!(hc.home_stage_m > 0)) hc.home_stage_m = mount_geo.home_stage_m();
      hc.home_blind_m = mount_geo.home_blind_m();
      hc.home_stage_min_m = mount_geo.home_stage_min_m();
      hc.home_stage_max_m = mount_geo.home_stage_max_m();
      hc.home_glimpse_near_m = mount_geo.home_glimpse_near_m();
      hc.home_retrace_min_m =mount_geo.home_retrace_min_m();
      hc.home_retrace_max_m = mount_geo.home_retrace_max_m();
      hc.home_final_max_m = mount_geo.home_final_max_m();
      hc.home_nofloor_near_m = mount_geo.home_nofloor_near_m();
      hc.home_nofloor_exempt_m = mount_geo.home_nofloor_exempt_m();
      hc.home_near_cert_m = mount_geo.home_near_cert_m();
    }
    if (o.range_none) {
      // The close approach and the body (docs/2026-12-09-close-approach.md): ONE half-width and margin for the planner's clearance and the stop's
      // corridor (the mapper's FloorConfig::corridor_half_m, set below); the sonar's explorer keeps the planner's own 0.10 + 0.08.
      CameraStopConfig& cs = parts.explore.config.camera;
      cs.near_approach = o.near_stop;
      parts.explore.config.seam_probe.enabled = o.floor_seam == "cross" && o.near_stop;  // the creeping probe (seam_probe.hpp): assumes no drop can be reached
      if (o.floor_seam == "cross" && !o.floor_v2)
        std::fprintf(stderr, "roverslam: slam_floor_seam = cross with slam_floor_model = v1: the probe's trigger is model v2's \"unknown, floor-like\", so no probe is begun\n");
      cs.rest_gap_m = o.rest_gap_mm / 1000.0;
      cs.body_front_m = o.body_front_mm / 1000.0;
      cs.lens_ahead_m = std::stod(conf.at("slam_cam_ahead_mm")) / 1000.0;
      follow_mount(mount_geo, &cs);  // the strip's far edge, the see-again distance and the no-floor mark move with the picture
      parts.explore.config.home_blind_m = mount_geo.home_blind_m();      if (!rest_gap_valid(cs.rest_gap_m)) {
        std::fprintf(stderr, "roverslam: the rest gap %d mm is over the owner's limit of 100 mm: refused\n", o.rest_gap_mm);
        return 2;
      }
      PlanParams& pp = parts.explore.config.plan;
      pp.body_radius_m = o.body_half_mm / 1000.0;
      pp.margin_m = o.body_margin_mm / 1000.0;
      pp.unknown_near_m = pp.body_radius_m;  // the body's footprint (was the nominal 0.10)
      std::fprintf(stderr,
                   "roverslam: camera stop: %s; rest gap %d mm, body half-width %d mm + margin %d mm (planner clearance and stop corridor %d mm), "
                   "front %d mm ahead of the axle\n",
                   o.near_stop ? "near" : "far", o.rest_gap_mm, o.body_half_mm, o.body_margin_mm, o.body_half_mm + o.body_margin_mm, o.body_front_mm);
      if (o.tof) {  // the sensor's stop is made from the same body: the rest gap, the front, the run-on, the corridor (docs/2026-12-09-tof-slam-side.md)
        TofStopConfig& ts = parts.explore.config.tof;
        ts.rest_gap_m = cs.rest_gap_m;
        ts.body_front_m = cs.body_front_m;
        ts.lead_s = cs.runon_s;
        follow_mount(tof_geo, std::stod(conf.at("slam_cam_ahead_mm")) / 1000.0, std::stod(conf.at("slam_mount_lens_ahead_mm")) / 1000.0, parts.map.config.tof.mount.ahead_m, &ts);
        // The probe's half of the trigger that is the sensor's (tof_probe.hpp): where its lowest row looks at the floor, from the mount.
        parts.explore.config.tof_band = tof_floor_band(parts.map.config.tof.mount, 8);
        if (parts.explore.config.seam_probe.enabled)
          std::fprintf(stderr, "roverslam: probe: begun only when the time-of-flight sensor sees nothing standing in its reach (lowest row on the floor %.2f to %.2f m)\n",
                       parts.explore.config.tof_band.lo_m, parts.explore.config.tof_band.hi_m);
        if (o.near_stop) {
          const double half = (o.body_half_mm + o.body_margin_mm) / 1000.0;
          parts.map.config.tof.corridor_half_m = half;
          parts.map.config.tof.corridor_centre_deg = std::atan(half) * 180.0 / 3.14159265358979323846 + 2.8125;
        }
      }
    }
    // The revisit rule needs the pose fixes to be applied: a trip back to look at known keyframes is made only when a match can correct the pose.
    if (o.pose_fix == "on" && o.corrections && !o.corrections_shadow && parts.explore.config.revisit_tries == 0) parts.explore.config.revisit_tries = 2;
    // A station's sweep settles frontier cells within look_r_m of it: the sonar's sweep sees to the walls, the camera's confirms floor to 0.75 m
    // (FloorConfig::far_confirm_m), so a frontier farther than about 0.4 m from the station is still to be looked at from nearer.
    if (o.range_none) parts.explore.config.look_r_m = std::min(parts.explore.config.look_r_m, 0.4);
    // The camera layer drops frames while the head pans faster than blur_dps (30): the sonar's sweep (70 degrees each side at 55 per second)
    // gave it nothing (2202 of 3136 frames dropped on the twin). The camera sees 27 degrees each side, so 45 at 25 per second covers the
    // same ground, with every frame.
    if (o.range_none) {
      parts.explore.config.sweep_half_deg = std::min(parts.explore.config.sweep_half_deg, 45.0);
      parts.explore.config.sweep_rate_dps = std::min(parts.explore.config.sweep_rate_dps, 25.0);
      // The camera's rate (docs/2026-12-08-camera-explore-rate.md): forward looks between sweeps, one retry of the given-up frontiers.
      // (the forward looks are off by default: on the twin they added path and false free and no coverage, and alone they ended 3 of 4 runs early)
      parts.explore.config.fwd_max_in_row = o.fwd_look >= 0 ? o.fwd_look : 0;
      parts.explore.config.fwd_look = parts.explore.config.fwd_max_in_row > 0;
      parts.explore.config.retry_passes = o.retry_passes >= 0 ? o.retry_passes : 1;
      // (a camera stop counts as an aborted leg by default: not counting them kept the rover driving into the corner after each stop, to 2 to 3 cm
      // of a wall on twin seed 2 in three runs, against 28 to 31 cm with them counted)
      parts.explore.config.camera_stops_abort = o.stop_aborts != 0;
      parts.explore.config.roll_legs = o.roll == 1;  // off by default: on the twin's lab it carried a leg on 0 to 1 times a run (the doc)
      parts.explore.config.look_giveup = o.look_giveup >= 1 ? o.look_giveup : 2;
      parts.explore.config.look_sweep_half_deg = o.look_sweep >= 0 ? o.look_sweep : 30;
      // The stops of the first real camera-only runs (docs/2026-12-09-camera-stops-real.md): 22 of 31 came within 1.1 s of a leg's start.
      parts.explore.config.fast_start_stops = o.fast_start != 0;
      parts.explore.config.second_looks = o.second_looks >= 0 ? o.second_looks : 1;
    }
    // What a run takes when the time-of-flight sensor is asked for and its frames are not arriving (explore_service.hpp begin_run): the camera's own sweep and look.
    parts.explore.tof_fallback.have = true;
    parts.explore.tof_fallback.sweep_half_deg = parts.explore.config.sweep_half_deg;
    parts.explore.tof_fallback.look_r_m = parts.explore.config.look_r_m;
    if (o.tof) {
      // The sensor sees 22.5 degrees each side of the head at once and certifies the floor to 1.1 m (and a level wall to 4 m) in each frame: a sweep
      // of 30 degrees each side covers 52 degrees beyond the axis, which is the camera's 27 plus a margin, in 4.8 s of the 7.2 s of 45; and a frontier
      // within 0.7 m of a station was looked at (the camera's confirms to 0.75 m). docs/2026-12-09-tof-slam-side.md says why.
      parts.explore.config.sweep_half_deg = std::min(parts.explore.config.sweep_half_deg, 30.0);
      parts.explore.config.look_r_m = std::min(std::max(parts.explore.config.look_r_m, 0.6), 0.7);
    }
    parts.explore.trace_path = o.explore_trace;
  }

  // Stations, keyframes and the saved map (station_keeper.hpp). A start is a NEW map unless --continue-map (or
  // slam_map_start = continue) says the rover is where the newest saved map left it: nothing here can check that
  // (matching is to come), so the default never draws a new reading into an old map at a place it may not be.
  const bool keep_on = map_on && o.keep;
  LoadedMap loaded;
  bool have_loaded = false;
  FrameOrigin origin;
  std::string new_why;            // set: this start is a NEW map, and why
  std::string how_start;          // "start" (the rule's own continue), "load" or "continue"
  std::string start_note;         // the line `make deployed` prints (start-status.txt)
  std::string rest_note;          // why there is no rest record to check against
  std::string at_home_by;         // who said, with load --at-home, that the rover is on the home marker
  bool at_home = false;           // ... and that it did
  StartLoad by_join;             // a join's word for the pose (JOIN_AND_CONTINUE: the load marker's `carried` line); by_join.carried when there is one
  bool pose_vouched = false;      // the pose is verified at the start by that word
  StartPlan start_plan;           // a verified start's plan (start_rule.hpp); empty otherwise
  StartWord start_word;           // the word a continued map's start was given (at home, a join's carried pose), as start_rule.hpp takes it
  StartPlace start_place;         // where that start places the rover, and the filter's start sd (start_rule.hpp place_start)
  if (keep_on && !o.maps_dir.empty()) {
    {  // the console asked for a new map (MapCommand NEW_MAP; the run before this one saved its map and ended): begin one, whatever was configured
      const std::string marker = o.maps_dir + "/" + kStartNewMarker;
      struct stat msb;
      if (::stat(marker.c_str(), &msb) == 0) {
        std::string text = read_small_text(marker);  // the console's marker says so; the mapper's own (a start whose check failed) says why
        new_why = text.empty() ? "the console asked for a new map" : text;
        std::fprintf(stderr, "roverslam: NEW map: %s%s\n", new_why.c_str(), o.continue_map ? " (not continuing the newest, as configured)" : "");
        o.continue_map = false;
        o.map_start = "new";
        o.map_id_given = false;
        std::remove(marker.c_str());
      }
    }
    {  // the console asked to load a saved map (MapCommand LOAD_MAP; the run before this one saved its map and ended): continue that one,
       // as --continue-map --map-id ID would, whatever was configured
      const std::string marker = o.maps_dir + "/" + kStartLoadMarker;
      if (std::FILE* mf = std::fopen(marker.c_str(), "r")) {
        char b[512] = {};
        const std::size_t got = std::fread(b, 1, sizeof b - 1, mf);
        std::fclose(mf);
        // line 1: the map's id; line 2, when someone vouched for the pose: "at-home <who>" or "carried <pose> <sd> <boot> <who>" (map_dir.hpp parse_start_load)
        const StartLoad sl = parse_start_load(std::string(b, got));
        const std::string& id = sl.id;
        std::remove(marker.c_str());
        if (valid_map_id(id)) {
          std::fprintf(stderr, "roverslam: the console asked to load the saved map %s: continuing it\n", id.c_str());
          o.continue_map = true;
          o.map_start = "load";
          o.map_id = id;
          o.map_id_given = true;
          new_why.clear();
          if (sl.at_home) {
            at_home = true;
            at_home_by = sl.by;
          } else if (sl.carried) {
            timespec bt{};
            clock_gettime(CLOCK_BOOTTIME, &bt);
            std::string stale;
            if (carried_fresh(sl, current_boot_id(), static_cast<std::int64_t>(bt.tv_sec) * 1000000000LL + bt.tv_nsec, &stale)) {
              by_join = sl;
            } else {
              std::fprintf(stderr, "roverslam: the marker's carried pose (by %s) is not taken: %s: map %s is loaded and its pose checked as any load's\n",
                           sl.by.c_str(), stale.c_str(), id.c_str());
            }
          } else if (sl.carried_bad) {
            std::fprintf(stderr, "roverslam: warning: the marker's carried pose is not usable: map %s is loaded unverified\n", id.c_str());
          }
        } else {
          std::fprintf(stderr, "roverslam: warning: the marker %s does not hold a map id: ignored\n", marker.c_str());
        }
      }
    }
    // (less a join's output nothing has gone on with: the rover was never on it, map_dir.hpp kJoinedMarker; a load names its map)
    const std::vector<MapSummary> saved = continuable_maps(o.maps_dir);
    // The start rule (docs/slam.md, "The start rule"): "verified" (the default) continues the newest saved map only when the rest check below finds
    // the rover where that map left it; "continue" always continues (the old --continue-map: the check only ends "unverified"); "new" never does;
    // "load" is the console's load by name (continued as it is, unverified, when no check can be made or it fails).
    const bool verified_start = o.map_start == "verified" && new_why.empty() && !saved.empty();
    if (o.continue_map || o.map_start == "continue" || o.map_start == "load" || verified_start) {
      std::string note;
      std::vector<std::string> ids;
      if (o.map_id_given) ids.push_back(o.map_id);
      else if (verified_start) ids.push_back(saved.front().id);  // only the newest: an older map is not where the rover has been
      else for (const MapSummary& m : saved) ids.push_back(m.id);
      for (const std::string& id : ids) {
        std::string why;
        if (load_map(o.maps_dir, id, parts.map.config.max_tiles, &loaded, &why)) {
          have_loaded = true;
          break;
        }
        note += (note.empty() ? "" : "; ") + id + ": " + why;
      }
      how_start = o.map_start == "load" ? "load" : verified_start ? "start" : "continue";
      if (have_loaded && verified_start) {  // the start rule (start_rule.hpp): what can check where the rover is, clean shutdown or not
        StartFacts f;
        f.map_id = loaded.info.map_id;
        f.clean = loaded.info.clean;
        f.home_map = loaded.info.has_home && loaded.info.home_marker;
        f.home_fix_on = map_on && rover_conf::home_marker_mode(o.home_setting, o.home_flag, conf.at("slam_odom_profile") == "twin", !o.sim_sensors.empty(), nullptr) == "fix";
        RestRecord rec;
        std::vector<unsigned char> jpeg;
        rest_note.clear();
        f.have_rest = load_rest_record(o.maps_dir + "/" + loaded.info.map_id, loaded.info.seq, &rec, &jpeg, &rest_note);
        f.rest_why = rest_note;
        start_plan = plan_verified_start(f);
        if (!start_plan.go_on) {
          new_why = start_plan.why_new;
          have_loaded = false;
          loaded = LoadedMap();
        } else {
          RestArm& ra = parts.keep.rest;
          ra.armed = true;
          ra.have_ref = start_plan.rest_check;
          if (start_plan.rest_check) {
            ra.rec = rec;
            ra.jpeg = std::move(jpeg);
          } else {
            ra.no_ref_why = rest_note;
          }
          ra.new_on_differ = true;
          ra.how = how_start;
          ra.after_cut = start_plan.after_cut;
          if (start_plan.home_check) {
            ra.home_window_ns = static_cast<std::int64_t>(kHomeStartWindowS * 1e9);
            parts.home.start_window_s = kHomeStartWindowS;
          }
          std::fprintf(stderr, "roverslam: the newest saved map %s was %s; what decides where the rover is: %s\n", loaded.info.map_id.c_str(),
                       start_plan.after_cut ? "NOT closed cleanly (a power cut or a kill): its pose's sd is raised" : "saved at a clean shutdown", start_plan.checks.c_str());
        }
      }
      if (have_loaded && at_home && !(loaded.info.has_home && loaded.info.home_marker)) {
        std::fprintf(stderr, "roverslam: --at-home: map %s was not begun on the home marker, so its origin says nothing about where the rover is: the saved pose is used, unverified\n",
                     loaded.info.map_id.c_str());
        at_home = false;
      }
      if (have_loaded && !verified_start) {  // a load or --continue-map: the check only ends "unverified" (the verified start armed its own above)
        const std::string mapdir = o.maps_dir + "/" + loaded.info.map_id;
        rest_note.clear();
        if (!at_home && !by_join.carried) {  // (a pose vouched for needs no view check: the operator's word, or the join's evidence)
          RestRecord rec;
          std::vector<unsigned char> jpeg;
          if (load_rest_record(mapdir, loaded.info.seq, &rec, &jpeg, &rest_note)) {
            parts.keep.rest.armed = true;
            parts.keep.rest.rec = rec;
            parts.keep.rest.jpeg = std::move(jpeg);
            parts.keep.rest.new_on_differ = false;
            parts.keep.rest.how = how_start;
          }
        }
      }
      if (have_loaded) {
        o.map_id = loaded.info.map_id;
        // The operator says the rover is on the home marker: the map's origin, heading along +x, placed by hand. A join carried the rover's pose
        // into this map (JOIN_AND_CONTINUE): there, with the sd the join gave. Otherwise the saved pose with its saved sd, raised when the map was not closed
        // cleanly (the rover may have been nudged while it was off). The sd is the filter's start covariance, not the frame's (start_rule.hpp place_start).
        start_word.at_home = at_home;
        start_word.carried = by_join.carried;
        start_word.x = by_join.x;
        start_word.y = by_join.y;
        start_word.heading = by_join.heading;
        start_word.sd_m = by_join.sd_m;
        start_word.sd_rad = by_join.sd_rad;
        LastPose last;
        last.have = loaded.info.have_last_pose;
        last.x = loaded.info.last_x;
        last.y = loaded.info.last_y;
        last.heading = loaded.info.last_heading;
        last.sd_m = loaded.info.have_last_sd ? loaded.info.last_sd_m : 0.0;  // (a manifest from before the sd was saved: 0, as those starts were)
        last.sd_rad = loaded.info.have_last_sd ? loaded.info.last_sd_rad : 0.0;
        start_place = place_start(start_word, last, start_plan);
        origin.on = true;
        origin.x = start_place.x;
        origin.y = start_place.y;
        origin.heading = start_place.heading;
        const auto start_sd_note = [](const StartPlace& sp) {
          if (sp.sd_pos_m <= 0 && sp.sd_heading_rad <= 0) return std::string();
          char b[120];
          std::snprintf(b, sizeof b, "; the filter's pose starts with sd %.2f m and %.1f deg", sp.sd_pos_m, sp.sd_heading_rad * 180.0 / kPi);
          return std::string(b);
        };
        std::fprintf(stderr,
                     "roverslam: continuing map %s: saved revision %llu (map revision %llu, %u tiles, %zu stations, %zu keyframes, %s); the rover is %s "
                     "x %.2f y %.2f heading %.0f deg%s%s%s\n",
                     o.map_id.c_str(), static_cast<unsigned long long>(loaded.info.seq), static_cast<unsigned long long>(loaded.info.map_revision),
                     static_cast<unsigned>(loaded.info.tile_count), loaded.info.stations.size(), loaded.info.keyframes.size(),
                     loaded.info.clean ? "saved at a clean shutdown" : "NOT saved at a clean shutdown: the last stop of the run may be missing",
                     at_home         ? "ON THE HOME MARKER (the operator's word, from the console; hand placement: 5 cm and 5 deg sd) at"
                     : by_join.carried ? "CARRIED BY A JOIN (continue from here: the join's evidence places it) at"
                                       : "TAKEN to be (poses carry MAP_UNVERIFIED until the check, a home fix or the operator says so) at",
                     origin.x, origin.y, origin.heading * 180.0 / kPi, loaded.revisions_refused ? "; newer revisions were damaged and are skipped: " : "",
                     loaded.note.c_str(), start_sd_note(start_place).c_str());
        if (at_home) {
          pose_vouched = true;
          std::fprintf(stderr, "roverslam: the pose is verified: %s says the rover is on the home marker (load --at-home)\n", at_home_by.c_str());
          start_note = "continuing map " + o.map_id + ", pose verified by the operator's word: " + at_home_by + " says the rover is on the home marker";
        } else if (by_join.carried) {
          pose_vouched = true;
          std::fprintf(stderr, "roverslam: the pose is verified by the join: %s carried it into this map (sd %.2f m, %.1f deg)\n", by_join.by.c_str(), by_join.sd_m,
                       by_join.sd_rad * 180.0 / kPi);
          start_note = "continuing map " + o.map_id + ", pose verified by the join: " + by_join.by + " (continue from here)";
        } else if (parts.keep.rest.armed) {
          start_note = "continuing map " + o.map_id + (start_plan.after_cut ? " after a power cut" : "") + ": the pose check is pending (" + how_start +
                       (start_plan.go_on ? ": " + start_plan.checks : std::string()) + ")";
        } else {
          start_note = "continuing map " + o.map_id + ", pose NOT verified: " + rest_note;
          std::fprintf(stderr, "roverslam: no rest check for this map: %s\n", rest_note.c_str());
        }
      } else {
        if (!ids.empty() && note.size() > 0 && new_why.empty())
          new_why = "no saved map could be loaded from " + o.maps_dir + " (" + note + ")";
        std::fprintf(stderr, "roverslam: %s: starting a NEW map\n", new_why.empty() ? "no saved map to go on with" : new_why.c_str());
        o.map_id_given = false;
        o.map_id.clear();
        o.continue_map = false;
      }
    } else if (!saved.empty() && new_why.empty()) {
      new_why = o.map_start == "new" ? "slam_map_start is new" : "the newest saved map was not asked for";
      std::fprintf(stderr, "roverslam: %zu saved map(s) in %s, the newest %s: starting a NEW map (%s)\n", saved.size(), o.maps_dir.c_str(), saved.front().id.c_str(), new_why.c_str());
    }
  }
  if (o.map_id.empty() || (!have_loaded && o.continue_map && !o.map_id_given)) o.map_id = "map-" + stamp_utc();
  if (!have_loaded && o.maps_dir.size() > 0 && keep_on && !o.map_id.empty()) {
    // a new id that is already a directory (two starts in one second, or an id that was asked for): a suffix, never over a saved map
    struct stat sb;
    int n = 1;
    const std::string base = o.map_id;
    while (::stat((o.maps_dir + "/" + o.map_id).c_str(), &sb) == 0 && n < 100) o.map_id = base + "-" + std::to_string(++n);
  }
  parts.explore.map_id = o.map_id;
  // A continued map is unverified until something checks it (the rest check, a home fix), or the operator vouches for it (CONFIRM_POSE, or
  // load --at-home): no start from the console on it before.
  parts.explore.map_unverified = have_loaded && !pose_vouched;
  if (o.start_creep) {  // the creeping first leg (start_creep.hpp): only where its strip is, at a new map's start, and only with every stop acting
    const char* why_not = start_creep_no_effect(o.range_none, o.strip_seen, o.near_stop, o.tilt_mode == "stop", !have_loaded);
    parts.explore.config.start_creep.enabled = why_not == nullptr;
    if (why_not != nullptr) std::fprintf(stderr, "roverslam: slam_start_creep = on has no effect: %s\n", why_not);
    else std::fprintf(stderr, "roverslam: creeping first leg: on (at most %d a run)\n", parts.explore.config.start_creep.max_creeps);
  }
  parts.explore.have_store = keep_on && !o.maps_dir.empty();
  if (keep_on && !o.maps_dir.empty()) {  // the line `make deployed` prints, at once; the check's outcome rewrites it
    if (!have_loaded) start_note = "NEW map " + o.map_id + (new_why.empty() ? ": no saved map to go on with" : ": " + new_why);
    write_start_status(o.maps_dir, start_note);
    std::fprintf(stderr, "roverslam: start: %s\n", start_note.c_str());
    parts.keep.start_note = start_note;
  }
  if (parts.keep.rest.armed) {  // the check's camera: what the core's own settings describe
    RestCheckParams& rp = parts.keep.rest.params;
    rp.cam.f = parts.core.camera.focal_px_full;
    rp.cam.tilt_rad = parts.core.camera.tilt_deg * kPi / 180.0;
    rp.cam.roll_rad = parts.core.camera.roll_deg * kPi / 180.0;
    rp.cam_width = parts.core.camera.full_width;
  }
  parts.keep.keeper.pan_sign = parts.core.pan_sign;
  parts.keep.enabled = keep_on;
  parts.keep.loaded = have_loaded ? &loaded : nullptr;
  parts.keep.origin = origin;
  // How well the start knows that place is the filter's start covariance (odometry.hpp OdomConfig::start_sd_*): the pose published, the explorer
  // and the fixes see it, and the fixes bring it down. 0 on a new map; the sd the last instance ended with on a continued one.
  parts.core.odom.start_sd_pos_m = have_loaded ? start_place.sd_pos_m : 0.0;
  parts.core.odom.start_sd_heading_rad = have_loaded ? start_place.sd_heading_rad : 0.0;
  parts.keep.keeper.root = keep_on ? o.maps_dir : std::string();
  parts.keep.keeper.map_id = o.map_id;
  parts.keep.keeper.pan_lag_ns = parts.map.config.pan_lag_ns;
  parts.keep.keeper.rule.pan_lag_ns = parts.map.config.pan_lag_ns;
  parts.keep.keeper.rule.pan_tau_ns = static_cast<std::int64_t>(o.pan_tau_ms) * 1000000LL;
  parts.keep.keeper.cell_m = parts.map.config.cell_m;
  // The home marker (docs/2026-12-09-home-fix.md): whether THIS map's origin is the yellow triangle. A NEW map is made with the setting's answer
  // (slam_home_marker, --home-marker; auto: yes on the real rover) and its manifest says so; a continued map keeps what it was made with.
  bool home_map = false;
  std::string home_why;
  const std::string home_mode = rover_conf::home_marker_mode(o.home_setting, o.home_flag, conf.at("slam_odom_profile") == "twin", !o.sim_sensors.empty(), &home_why);
  if (map_on) {
    if (have_loaded) {
      home_map = loaded.info.has_home && loaded.info.home_marker;
      home_why = loaded.info.has_home ? "the continued map's own" : "the continued map was made before maps said, so it has none";
    } else {
      home_map = home_mode != "off";
    }
  }
  o.home_fix = home_mode;  // off: no detector even on a home map; watch: judged and recorded, nothing applied; fix: applied when the rover stands
  parts.home.map_at_home = home_map;
  parts.explore.home_map = home_map;  // MapStatus.home_map: this map's manifest says "home 1" (a continued map's own)
  parts.home.enabled = home_map && home_mode != "off";
  {
    HomeServiceConfig& hc = parts.home.cfg;
    hc.camera = parts.core.camera;
    follow_mount(mount_geo, &hc.marker);  // the detector's range limits: the strip's edge and the tape's thickness in rows
    hc.marker.scale_prior_m = static_cast<double>(o.home_size_prior_mm) / 1000.0;
    hc.pan_sign = parts.core.pan_sign;
    hc.pan_lag_ns = parts.map.config.pan_lag_ns;
    hc.rate_hz = static_cast<double>(o.home_rate_dhz) / 10.0;
    hc.fix.act = home_mode == "fix";
    hc.fix.min_finds = o.home_finds;
    hc.fix.window_s = static_cast<double>(o.home_window_ms) / 1000.0;
    hc.fix.min_point_finds = o.home_point_finds;
    hc.fix.gate_cap_m = static_cast<double>(o.home_cap_mm) / 1000.0;
    hc.fix.guard_base_m = static_cast<double>(o.home_guard_base_mm) / 1000.0;
    hc.fix.guard_per_m = static_cast<double>(o.home_guard_per_m_mm) / 1000.0;
    hc.fix.max_speed_mps = static_cast<double>(o.home_speed_mmps) / 1000.0;
    hc.fix.max_turn_rad_s = static_cast<double>(o.home_turn_dps) * kPi / 180.0;
  }
  // The breakaway floors (breakaway.hpp, the explorer's drive levels): a continued map restores its own; a NEW map starts from the floors of the
  // newest saved map that has any (the rover's floor is the rover's, not one room's; an easy start sinks a floor by 0.02), so that the next run
  // starts at the level that worked. They are saved with every revision, whether or not this run explores.
  if (keep_on && !o.maps_dir.empty()) {
    std::string from;
    if (have_loaded && loaded.info.has_floors) {
      for (int k = 0; k < 4; ++k) parts.explore.floors[k] = loaded.info.floors[k];
      parts.explore.have_floors = true;
      from = loaded.info.map_id;
    } else if (last_saved_floors(o.maps_dir, parts.explore.floors, &from)) {
      parts.explore.have_floors = true;
    }
    if (parts.explore.have_floors)
      std::fprintf(stderr, "roverslam: drive floors from map %s: forward %.2f, reverse %.2f, pivot left %.2f, pivot right %.2f\n", from.c_str(),
                   static_cast<double>(parts.explore.floors[0]), static_cast<double>(parts.explore.floors[1]),
                   static_cast<double>(parts.explore.floors[2]), static_cast<double>(parts.explore.floors[3]));
  }
  // The off-limits rectangles: a continued map's own (saved with each revision; the console may have changed them) win over the configured
  // ones (--off-limits, slam_off_limits). A map saved before they were kept has none: the configured ones hold.
  std::string off_limits_from;  // the continued map's id when its list is the one used
  if (have_loaded && loaded.info.has_off_limits) {
    OffLimits saved;
    if (saved.from_text(loaded.info.off_limits_text)) {
      o.explore_cfg.off_limits = saved;
      parts.explore.config.off_limits = saved;
      off_limits_from = loaded.info.map_id;
    } else {
      std::fprintf(stderr, "roverslam: warning: the continued map's off-limits rectangles cannot be read: the configured ones are used\n");
    }
  }
  {
    std::FILE* bf = std::fopen("/proc/sys/kernel/random/boot_id", "r");
    char bid[80] = {};
    if (bf != nullptr) {
      if (std::fgets(bid, sizeof bid, bf) != nullptr) {
        char* nl = std::strchr(bid, '\n');
        if (nl != nullptr) *nl = '\0';
      }
      std::fclose(bf);
    }
    parts.keep.keeper.boot_id = bid;
  }
  parts.keep.view.enabled = o.view_keyframes;  // (single-view keyframes while no run is on: the same sharp-frame limits as the home marker's finds)
  parts.keep.view.d_m = o.view_d_mm / 1000.0;
  parts.keep.view.a_rad = static_cast<double>(o.view_deg) * kPi / 180.0;
  parts.keep.view.gap_s = o.view_gap_ms / 1000.0;
  parts.keep.view.max_speed_mps = o.home_speed_mmps / 1000.0;
  parts.keep.view.max_turn_rad_s = static_cast<double>(o.home_turn_dps) * kPi / 180.0;
  parts.keep.station.pan_sign = parts.core.pan_sign;
  parts.keep.station.lost_ok = o.pose_fix == "on" && o.corrections && !o.corrections_shadow;  // a LOST pose still makes a station, which a match can find again
  parts.keep.station.no_range = o.range_none; // no sonar readings to count: the pan's sweep is the station's (station.hpp)
  if (o.range_none) parts.keep.station.sweep_span_deg = 80.0;  // the camera-as-range sweep is +-45 deg: 90 deg of pan, under the sonar's 100

  // The camera front end: made here, before any thread runs, so that OpenCV's buffers exist (it
  // warms them up in its constructor) before the first frame.
#if defined(ROVERSLAM_HAVE_OPENCV)
  const int frame_w = (std::stoi(conf.at("stream_width")) + 1) / 2, frame_h = (std::stoi(conf.at("stream_height")) + 1) / 2;
  const std::unique_ptr<rover::slam::ImageTracker> tracker = rover::slam::make_cv_tracker(parts.core, o.cv_threads, &boot_ns, frame_w, frame_h);
  if (o.frontend && decoder != nullptr) parts.tracker = tracker.get();
#else
  if (o.frontend && o.decode) std::fputs("roverslam: built without OpenCV: no camera front end\n", stderr);
#endif
  const bool frontend_on = parts.tracker != nullptr;

  // The keyframes: ORB (orb_describer.cpp), its own JPEG decoder (the frame thread's handle is not shared) and the HTTP
  // endpoint that serves the JPEGs. All three or none: a keyframe is announced with a URL that must work.
  std::unique_ptr<KeyframeDescriber> describer;
  std::unique_ptr<KeyframeHttp> http;
  GreyDecoder* keep_decoder = nullptr;
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  TjDecoder tj_keep;
  if (decoder != nullptr && tj_keep.ok()) keep_decoder = &tj_keep;
#elif defined(ROVERSLAM_HAVE_LIBJPEG)
  LibjpegDecoder lj_keep;
  if (decoder != nullptr) keep_decoder = &lj_keep;
#endif
  const bool keyframes_wanted = keep_on && o.keyframes && !o.maps_dir.empty() && o.http_port > 0 && keep_decoder != nullptr;
#if defined(ROVERSLAM_HAVE_OPENCV)
  if (keyframes_wanted) describer = make_orb_describer(500);
#endif
  if (keyframes_wanted && describer) {
    http.reset(new KeyframeHttp(o.maps_dir + "/" + o.map_id, o.http_port));
    std::string he;
    if (!http->start(&he)) {
      std::fprintf(stderr, "roverslam: warning: no keyframes: the HTTP endpoint cannot start (%s)\n", he.c_str());
      http.reset();
      describer.reset();
    }
  } else if (keep_on && o.keyframes && !o.maps_dir.empty() && o.http_port > 0) {
    std::fputs("roverslam: warning: no keyframes: this build has no OpenCV or no JPEG decoder\n", stderr);
  }
  parts.keep.describer = describer.get();
  parts.keep.decoder = keep_decoder;
  // The corrector (--corrections): the matcher looks through the camera the core's own settings describe, the sonar veto and the graph use
  // the head's place the mapper uses.
  parts.keep.live.enabled = o.corrections && keep_on && describer != nullptr;
  parts.keep.live.trace_path = o.corrections_trace;
  // What an applied correction does to the map already drawn (slam_corrections_redraw): reanchor moves the ledger's epochs with their stations (map_ledger.hpp;
  // the mapper keeps the ledger only where the corrector applies, so shadow and off are as they were); sweeps draws the grid again from the sonar's arcs (with
  // none it would blank the camera's map, so not then: live_correction.hpp); none moves the frame only.
  parts.keep.live.reanchor = o.corrections_redraw == "reanchor";
  parts.keep.live.redraw = o.corrections_redraw == "sweeps" && !o.range_none;
  if (parts.keep.live.enabled && parts.keep.live.reanchor && !o.corrections_shadow) parts.map.config.ledger_max_entries = kLedgerMaxEntries;
  parts.keep.live.corr.fix.enabled = o.pose_fix != "off";
  parts.keep.live.corr.fix.act = o.pose_fix == "on" && !o.corrections_shadow;
  parts.keep.live.apply = !o.corrections_shadow;  // shadow: the record only (live_correction.hpp)
  if (o.pose_fix != "off" && !o.corrections) std::fputs("roverslam: warning: --pose-fix needs --corrections: no fixes\n", stderr);
  if (o.corrections && !parts.keep.live.enabled) std::fputs("roverslam: warning: --corrections needs the keyframes (the maps' directory, the HTTP port, OpenCV and a JPEG decoder): no corrections\n", stderr);
  corrector_config_from(parts.core, parts.map.config, o.pan_tau_ms, &parts.keep.live.corr);  // (corrector_setup.hpp: shared with slam-landmarks)
  // A join on the bus (JOIN_MAPS) matches each saved map through the mount it was made with, and a new map's manifest says this run's (rover-bot#164).
  parts.keep.mount = mount_lines(core_conf);
  parts.keep.join_corr_for_mount = corrector_for_mount(core_conf, parts.keep.live.corr, o.pan_tau_ms);
  // The camera's floor (--floor): rs-map's own colour decoder; off unless asked (docs/2026-12-06-floor-follower.md says why).
  GreyDecoder* floor_decoder = nullptr;
  const bool want_floor = o.floor || o.range_none;  // (no range sensor: the camera's floor is what stops the rover, whatever --floor says)
  const bool want_floor_decoder = want_floor || parts.home.enabled;  // (the home marker's frames are decoded by the same decoder, in the same ring)
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  TjDecoder tj_floor;
  if (decoder != nullptr && want_floor_decoder && tj_floor.ok()) floor_decoder = &tj_floor;
#elif defined(ROVERSLAM_HAVE_LIBJPEG)
  LibjpegDecoder lj_floor;
  if (decoder != nullptr && want_floor_decoder) floor_decoder = &lj_floor;
#endif
  if (parts.home.enabled && floor_decoder == nullptr) {
    std::fputs("roverslam: warning: home marker: no JPEG decoder for the detector: the home fix is OFF\n", stderr);
    parts.home.enabled = false;
  }
  if (o.range_none && !map_on && o.range_flag.empty() && o.range_setting == "auto") {
    // The profile's default, on a run with no map: there is no explorer to stop, so there is nothing to refuse (a recorder, a diagnostic run).
    std::fputs("roverslam: no map, so no explorer: the camera is not set up as the range sensor (slam_range_sensor = auto)\n", stderr);
    o.range_none = false;
  }
  if (o.range_none && (floor_decoder == nullptr || !map_on)) {
    // Without the camera layer there is nothing to stop the explorer: it would drive blind. Not a warning.
    std::fputs("roverslam: slam_range_sensor = none needs the camera as the range sensor: it needs the map (no --no-map, no --no-bus) and a JPEG decoder\n", stderr);
    return 2;
  }
  if (want_floor && (floor_decoder == nullptr || !map_on)) std::fputs("roverslam: warning: no camera floor: it needs the map and a JPEG decoder\n", stderr);
  parts.map.floor_decoder = floor_decoder;
  parts.map.config.floor.enabled = want_floor && floor_decoder != nullptr && map_on;
  parts.map.config.floor.follower.model = o.floor_v2 ? 2 : 1;
  if (o.range_none) {
    // The camera layer as a range sensor (rover-bot#123): no sonar certificate (the model is declared from the first 3 frames, then driven
    // over), the exposure compensation, 10 frames a second, and nothing farther than 0.75 m from the lens becomes free floor at once.
    // (Frames come at 15 a second and the producer's due() takes one in at least period_s, so every second frame: 7.5 a second; the ring
    // holds 8, a second of them, for a decode that takes long.)
    FloorConfig& fc = parts.map.config.floor;
    fc.sonar_certifies = false;
    fc.start_frames = 3;
    fc.follower.expose_pct = 45;
    fc.period_s = 0.1;
    fc.far_confirm_m = 0.75;
    fc.declare_strip = true;
    fc.strip_seen = o.strip_seen;
    fc.start_floor_only = o.start_floor_only;
    fc.seam.enabled = o.floor_seam != "off";
    // (seam_act, the classifier's effects, stays off: the classifier flickers and is not a trigger; slam_floor_seam = cross is the creeping probe)
    // The stop's corridor: the body's width plus the margin (the same setting as the planner's clearance); the far stop keeps its 0.16 m.
    if (o.near_stop) fc.corridor_half_m = (o.body_half_mm + o.body_margin_mm) / 1000.0;
    parts.map.floor_ring = 8;
  }
  // The camera's floor model (floor_model_store.hpp, rover-bot#123): a continued map's own saved one, else the default (declared from the first frames).
  if (parts.map.config.floor.enabled && keep_on) {
    const FloorModelChoice fm = choose_floor_model(have_loaded ? &loaded : nullptr);
    std::fprintf(stderr, "roverslam: %s\n", fm.line.c_str());
    parts.keep.have_floor_model = fm.saved;
    parts.keep.floor_model = fm.model;
    if (have_loaded && !o.maps_dir.empty()) {  // the start's line says which (the check's outcome rewrites it with the same ending)
      parts.keep.floor_brief = fm.brief;
      parts.keep.start_note += fm.brief;
      write_start_status(o.maps_dir, parts.keep.start_note);
    }
  } else if (have_loaded && loaded.info.has_floor_model) {
    std::fputs("roverslam: floor model: not used (no camera floor this run); the map's saved one is kept with its revisions\n", stderr);
  }
  std::string keyframe_host = o.keyframe_host.empty() ? hostname() + ".local" : o.keyframe_host;
  const std::string url_base = "http://" + keyframe_host + ":" + std::to_string(http ? http->port() : o.http_port);
  parts.imu.game_rotation_us = o.grv_us;
  parts.imu.gyro_us = o.gyro_us;
  parts.imu.accel_us = o.accel_us;
  // The poll period is never slower than the shortest report interval: a slower one only batches more per visit
  // and stamps later.
  double poll_ms = o.poll_ms;
  for (const std::uint32_t us : {o.grv_us, o.gyro_us, o.accel_us}) {
    if (us != 0 && static_cast<double>(us) / 1000.0 < poll_ms) poll_ms = static_cast<double>(us) / 1000.0;
  }
  parts.imu.poll_ns = static_cast<std::int64_t>(poll_ms * 1e6);
  parts.imu_keep_on = o.keep_imu;
  parts.bus_join_ns = static_cast<std::int64_t>(o.bus_join_ms) * 1000000;
  // The sensor's orientation: one place decides. The real sensor's frames are mirrored on the new head (slam_tof_flip_cols = 1); the twin's frames
  // (sim/tof_model.py: row 0 the top, column 0 the left, as seen from behind the sensor) are already the scene's, so the twin profile flips nothing.
  parts.tof_flip_cols = o.sim_tof.empty() && o.tof_flip_cols;
  parts.tof_flip_rows = o.sim_tof.empty() && o.tof_flip_rows;
  if (!o.sim_tof.empty() && (o.tof_flip_cols || o.tof_flip_rows))
    std::fputs("roverslam: --sim-tof: the twin's frames are already the scene's orientation: slam_tof_flip_cols/rows are not applied\n", stderr);
  if (o.tof_read || !o.sim_tof.empty()) std::fprintf(stderr, "roverslam: time-of-flight orientation: columns %s, rows %s\n", parts.tof_flip_cols ? "flipped" : "as given", parts.tof_flip_rows ? "flipped" : "as given");
  // The gyro, once, before anything runs (rover-bot#240): does the IMU ANSWER? Brought up with the IMU thread's own driver and listened to for 3 s, on
  // a helper thread with a hard deadline. Silent: the service starts anyway (the IMU thread goes on trying, and a gyro that comes up late is used),
  // and every run says what it is on. Hung: no IMU thread, and the bus object is left alone for ever.
  if (imu != nullptr) {
    switch (probe_imu(imu, parts.imu, 3000000000, 5000000000)) {
      case ProbeResult::kAnswered: imu_status = "on: answered"; break;
      case ProbeResult::kSilent: imu_status = "absent: no report in 3 s (the device opened, nothing answered)"; break;
      case ProbeResult::kHung:
        imu_status = "absent: bus not answering (a line held low? the IMU's start took 0.5 s or more a transaction, or did not return in 5 s)";
        g_abandoned_bus = imu_bus_owner.release();  // (leaked: a helper thread is left in the kernel with it)
        imu_bus_hung = true;
        imu = nullptr;
        break;
    }
    if (imu_status != "on: answered") std::fprintf(stderr, "roverslam: warning: IMU %s\n", imu_status.c_str());
  }
  {  // the policy the explore service judges each run by (sensor_presence.hpp): a gyro is expected when an IMU is configured, or the twin supplies one
    parts.explore.gyro.expected = o.imu || !o.sim_sensors.empty();
    parts.explore.gyro.require = o.require_imu;
    parts.explore.gyro.window_ns = static_cast<std::int64_t>(o.imu_window_ms) * 1000000;
    // MapStatus.end_text while idle (maprun status prints it only after a run, so a console learns of it in the first answer too): said first, short
    if (parts.explore.gyro.expected && o.sim_sensors.empty() && imu_status != "on: answered" && !parts.keep.start_note.empty())
      parts.keep.start_note = "NO GYRO: imu absent. " + parts.keep.start_note;
    if (!parts.explore.gyro.expected) {
      std::fprintf(stderr, "roverslam: NO GYRO: no IMU is configured: runs go ahead without it; %s\n", gyro_protections_off());
    } else if (imu == nullptr && o.sim_sensors.empty()) {
      std::fprintf(stderr, "roverslam: NO GYRO: the IMU is not there (%s): %s; %s\n", imu_status.c_str(),
                   o.require_imu ? "runs are REFUSED (slam_require_imu = on)" : "runs go ahead without it (slam_require_imu = off)", gyro_protections_off());
    } else if (imu != nullptr && imu_status != "on: answered") {
      std::fprintf(stderr, "roverslam: NO GYRO yet: the IMU has not answered: %s; %s\n",
                   o.require_imu ? "runs are REFUSED until it does (slam_require_imu = on)" : "a run that starts before it does goes ahead without it (slam_require_imu = off)",
                   gyro_protections_off());
    }
  }

  // The explore service is what a run is, so a per-run recording needs it (the bus and the map).
  const bool per_run = !runs_dir.empty() && parts.explore.enabled;
  // The record is published (rec_publish.hpp) whenever the bus is on, recorded to files or not: the recorder thread then runs, and with
  // no recording its writer only keeps the pre-roll.
  const bool rec_on = o.bus && o.rec_publish;
  rover::slam::rec::RecordPublisher rec_pub(static_cast<std::uint64_t>(wall_ns() / 1000));  // Header.stream: this process, its start in us (UTC)
  // The ring (rec_ring.hpp): numbers and keeps the last 180 s of everything published on the ringed topics, for rec/status and rec/replay.
  std::unique_ptr<rover::slam::rec::Ring> rec_ring;
  if (rec_on) rec_ring.reset(new rover::slam::rec::Ring(rec_pub.stream()));
  if (rec_on) {
    rover::slam::rec::set_tap(&rec_pub);
    rec_pub.columns(rover::slam::rec::kOdom, rover::slam::kOdomCsvHeader, sizeof rover::slam::kOdomCsvHeader - 1);
  }
  // The time-of-flight sensor's reader (slam_tof_read = on; tof_read_loop.hpp, pi/tof/tof_source.hpp): on slam_tof_dev, a thread of the
  // app's from start() to stop(). Made before the app, so that it outlives it.
  // The node may be missing or come and go (a USB adapter, rover-bot#143): NodeTransport opens it with the sensor's lock, and again when it is back (tof_node.hpp).
  rover::tof::NodeTransport tof_bus(o.tof_dev, kTofAddress, kTofChunkBytes);
  const bool tof_shares_bus = rover::tof::same_bus(o.tof_dev, o.imu_dev);  // (a symlink such as /dev/i2c-tof is followed)
  std::unique_ptr<rover::tof::Vl53l8cxSource> tof_source;
  std::unique_ptr<TofReadLoop> tof_loop;
  std::string tof_status = "off";
  if (o.tof_read && imu_bus_hung && tof_shares_bus) {  // the same bus, and it does not answer: a reader would only hang on it as well
    tof_status = "absent: bus not answering (" + o.tof_dev + " did not answer the IMU's start)";
    std::fprintf(stderr, "roverslam: warning: slam_tof_read = on but no time-of-flight sensor is read (%s)\n", tof_status.c_str());
  } else if (o.tof_read) {
    // Not there (no USB adapter) or held by another program (a tof_dump on the bench): the reader is made all the same, and tries again every 5 s before
    // it touches the sensor; meanwhile the sensor shows as absent, with which of the two it is (TofPresence, MapStatus).
    std::string why;
    const bool ready = tof_bus.ready(&why);
    rover::tof::Config tc;
    tc.side = 8;
    tc.hz = o.tof_hz;
    char where[160];
    std::snprintf(where, sizeof where, "%s at 0x%02x", o.tof_dev.c_str(), kTofAddress);
    // The pause after each transaction and the wait before the first start are for the IMU's polls: on a bus of the sensor's own there are none.
    tof_source.reset(new rover::tof::Vl53l8cxSource(tof_bus, tc, kTofChunkBytes, tof_shares_bus ? kTofYieldMs : 0, where));
    TofLoopConfig lc;
    if (!tof_shares_bus) lc.start_delay_ns = 0;
    std::fprintf(stderr, "roverslam: time-of-flight: %s is %s\n", o.tof_dev.c_str(), tof_shares_bus ? "the IMU's bus: a pause after every transaction" : "not the IMU's bus: no pauses");
    tof_loop.reset(new TofReadLoop(tof_source.get(), lc, [](const std::string& line) { std::fprintf(stderr, "roverslam: %s\n", line.c_str()); }));
    // (not "on": the device node opened. "On" is the first ranging frame; the state at each run's start and at the end is in the recording, rover-bot#240)
    tof_status = std::string("reader started, not yet ranging: ") + tof_source->describe();
    if (!ready) {
      tof_loop->set_gate([&tof_bus](std::string* w) { return tof_bus.ready(w); }, 5000000000, [&tof_bus] { return tof_bus.absent(); });
      tof_status = (tof_bus.absent() ? "absent: " : "waiting for the device: ") + why + "; " + tof_source->describe();
      std::fprintf(stderr, "roverslam: warning: the time-of-flight sensor is not read yet (%s); trying again every 5 s\n", why.c_str());
    }
  }
  Slam<RunWriter, PiImuBus> slam(parts, recording || per_run || rec_on ? &writer : nullptr, imu);
  if (tof_loop) slam.set_tof_reader(tof_loop.get());
  {
    std::string kerr;
    if (slam.keeper() != nullptr) slam.keeper()->set_home_marker(home_map);  // a NEW map's manifest says whether its origin is the home marker (a saved map's own stays)
    if (slam.keeper() != nullptr) slam.keeper()->set_mount(parts.keep.mount);  // ... and the camera's mount (a saved map's own stays; map_dir.hpp)
    if (!slam.prepare_keep(&kerr)) {
      std::fprintf(stderr, "roverslam: %s\n", kerr.c_str());
      return 1;
    }
    if (!kerr.empty()) std::fprintf(stderr, "roverslam: warning: maps are NOT saved: %s\n", kerr.c_str());
  }

  // The recording's first meta lines, on disk before anything runs, so that a run that dies leaves
  // them.
  const std::int64_t t_start = boot_ns();
  RunMeta base_meta;  // what does not change from one recording to the next (a run's recording starts with these, then its own)
  base_meta.emplace_back("roverslam", ROVERSLAM_VERSION);
  base_meta.emplace_back("host", hostname());
  base_meta.emplace_back("stream_url", o.url);
  base_meta.emplace_back("imu_status", imu_status);  // "on: answered", or why not ("absent: no report in 3 s ...", "absent: bus not answering ..."): never "on" for a device that only opened
  base_meta.emplace_back("imu_require", o.require_imu ? "on" : "off");
  base_meta.emplace_back("imu_window_ms", std::to_string(o.imu_window_ms));
  base_meta.emplace_back("gyro_protections_without_imu", gyro_protections_off());
  base_meta.emplace_back("imu_dev", o.imu_dev);
  base_meta.emplace_back("imu_addr", std::to_string(o.imu_addr));
  base_meta.emplace_back("tof_read", tof_status);
  base_meta.emplace_back("tof_flip_cols", parts.tof_flip_cols ? "1" : "0");  // the orientation applied to every frame in the recording (a frame in it is the scene's)
  base_meta.emplace_back("tof_flip_rows", parts.tof_flip_rows ? "1" : "0");
  base_meta.emplace_back("imu_grv_interval_us", std::to_string(o.grv_us));
  base_meta.emplace_back("imu_gyro_interval_us", std::to_string(o.gyro_us));
  base_meta.emplace_back("imu_accel_interval_us", std::to_string(o.accel_us));
  base_meta.emplace_back("imu_poll_ms", std::to_string(poll_ms));
  base_meta.emplace_back("robot_id", o.robot_id);
  // Where the camera and the sensor stand (the effective settings: what the front end and the floor layer used): the replay tools read the
  // recording with its own mount, and a recording without these lines is an old-mast recording (recording_mount.hpp, rover-bot#226).
  for (const auto& kv : mount_meta_lines(core_conf)) base_meta.emplace_back(kv.first, kv.second);
  base_meta.emplace_back("bus", o.bus ? "on" : "off");
  base_meta.emplace_back("frame_queue", std::to_string(parts.cap.rec_frames));
  base_meta.emplace_back("frontend_status", frontend_on ? "on" : "off");
  base_meta.emplace_back("frontend_geometry", geometry_text(parts.core.camera));
  base_meta.emplace_back("frontend_cv_threads", std::to_string(o.cv_threads));
  base_meta.emplace_back("gyro_sign", std::to_string(static_cast<int>(parts.core.gyro_sign)));
  base_meta.emplace_back("pan_sign", std::to_string(static_cast<int>(parts.core.pan_sign)));
  if (recording) {
    writer.meta("roverslam", ROVERSLAM_VERSION);
    writer.meta("host", hostname());
    writer.meta("started_boot_ns", std::to_string(t_start));
    writer.meta("started_wall_ns", std::to_string(wall_ns()));
    for (std::size_t i = 2; i < base_meta.size(); ++i) writer.meta(base_meta[i].first, base_meta[i].second);
    writer.flush();
  }
  // One recording for each exploring run (slam_record_dir): the explore service tells this when a run begins and ends.
  ExtrasList extras_list;                       // (before the recorder: it outlives it)
  std::unique_ptr<LiveExtras> live_extras;
  std::unique_ptr<RunRecorder> run_recorder;
  if (per_run && slam.explore() != nullptr) {
    RunRecorderConfig rc;
    rc.dir = runs_dir;
    rc.keep_bytes = static_cast<std::uint64_t>(std::stoll(conf.at("slam_record_keep_mb"))) << 20;
    rc.map_id = o.map_id;
    rc.map_dir = keep_on && !o.maps_dir.empty() ? o.maps_dir + "/" + o.map_id : std::string();
    rc.base_meta = base_meta;
    run_recorder.reset(new RunRecorder(writer, rc));
    slam.set_run_recorder(run_recorder.get());  // (the explore service's observer; a hand drive's episode begins and ends the same recording)
    // home.csv, home-fixes.csv and the home_* counters of each run; corrections.csv and the corr_* counters (the corrector's record, shadow or on)
    extras_list.add(slam.frame_cost());  // the run's cost per frame and frames dropped (run_frame_cost_*, run_frames_*: rover-bot#38)
    extras_list.add(slam.home());
    if (o.corrections && slam.keeper() != nullptr) {
      live_extras.reset(new LiveExtras(slam.keeper()));
      extras_list.add(live_extras.get());
    }
    if (!extras_list.empty()) run_recorder->set_extras(&extras_list);
  }

  // The bus thread: opens the session, publishes the pose (the results rs-core queued for it, at most one
  // message each 5 ms wake-up: the newest) and keeps the session until told to stop. All the bus's work,
  // and its allocations, are on this thread; rs-core only fills a queue.
  std::atomic<bool> bus_stop{false};
  std::atomic<bool> bus_ok{false};
  std::atomic<bool> bus_failed{false};
  std::string bus_error;
  PoseStats pose_stats;
  MapPubStats map_pub_stats;
  bool map_pub_ran = false;
  StationPubStats stn_pub_stats;
  bool stn_pub_ran = false;
  const bool pose_on = o.bus && o.pose;
  std::thread bus_thread;
#if defined(ROVERSLAM_HAVE_ZENOH)
  if (o.bus) {
    bus_thread = std::thread([&] {
      name_thread("rs-bus");
      ZenohBus bus;
      if (rec_ring) bus.set_ring(rec_ring.get());
      std::string e;
      if (!bus.open(o.robot_id, &slam.ingest(), o.connect, &e, pose_on, map_on, slam.explore() != nullptr, keep_on)) {
        bus_error = e;
        bus_failed.store(true);
        return;
      }
      bus_ok.store(true);
      // The run's record (rec_publish.hpp): a thread of its own takes the queue the producers fill, batches, encodes and puts, so
      // that neither they nor this thread's pose and map wait on it. It ends after this loop, with a last pass that sends everything.
      std::atomic<bool> rec_stop{false};
      std::thread rec_thread, replay_thread;
      if (rec_on) {
        std::string re;
        if (!bus.open_record(o.robot_id, &re)) {
          std::fprintf(stderr, "roverslam: the record is not published: %s\n", re.c_str());
        } else {
          rec_thread = std::thread([&] {
            name_thread("rs-recpub");
            const std::int64_t t0 = boot_ns();
            const auto put = [&](int topic, const unsigned char* d, std::size_t n) { return bus.put_rec(topic, d, n); };
            bool rec_synced = robo::bus::clock_synced();
            std::int64_t rec_synced_at = t0, status_at = t0;
            std::vector<unsigned char> status_buf(16384);
            for (;;) {
              const bool last = rec_stop.load();
              const std::int64_t now = boot_ns();
              if (now - rec_synced_at >= 1000000000) {
                rec_synced = robo::bus::clock_synced();
                rec_synced_at = now;
              }
              rec_pub.pump(put, now, static_cast<std::uint64_t>(wall_ns()), rec_synced, last);
              if (rec_ring && (now - status_at >= 1000000000 || last)) {  // rec/status: what the ring holds, every second
                status_at = now;
                const std::size_t n = rec_ring->status(static_cast<std::uint64_t>(wall_ns()), rec_synced, now, status_buf.data(), status_buf.size());
                if (n > 0) bus.put_rec_status(status_buf.data(), n);
              }
              if (last) break;
              sleep_for_ns(10000000);
            }
            timespec cpu{};
            clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cpu);
            const double secs = static_cast<double>(boot_ns() - t0) / 1e9;
            const rover::slam::rec::Stats rs = rec_pub.stats();
            std::uint64_t msgs = 0, bytes = 0;
            for (int t = 0; t < rover::slam::rec::kTopics; ++t) {
              msgs += rs.messages[t];
              bytes += rs.bytes[t];
            }
            std::fprintf(stderr,
                         "roverslam: record: %llu messages, %llu bytes in %.1f s (%.1f KB/s: events %.1f, frames %.2f, odom %.1f, explore-trace %.1f, other tables %.2f), "
                         "%llu items dropped (queue full), %llu not put, %llu frames without a pan; rs-recpub cpu %.3f s (%.3f %%)\n",
                         static_cast<unsigned long long>(msgs), static_cast<unsigned long long>(bytes), secs, secs > 0 ? static_cast<double>(bytes) / 1e3 / secs : 0.0,
                         secs > 0 ? static_cast<double>(rs.bytes[rover::slam::rec::kTopicEvents]) / 1e3 / secs : 0.0,
                         secs > 0 ? static_cast<double>(rs.bytes[rover::slam::rec::kTopicFrames]) / 1e3 / secs : 0.0,
                         secs > 0 ? static_cast<double>(rs.bytes[rover::slam::rec::kTopicTable + rover::slam::rec::kOdom]) / 1e3 / secs : 0.0,
                         secs > 0 ? static_cast<double>(rs.bytes[rover::slam::rec::kTopicTable + rover::slam::rec::kExploreTrace]) / 1e3 / secs : 0.0,
                         secs > 0 ? static_cast<double>(bytes - rs.bytes[rover::slam::rec::kTopicEvents] - rs.bytes[rover::slam::rec::kTopicFrames] -
                                                        rs.bytes[rover::slam::rec::kTopicTable + rover::slam::rec::kOdom] -
                                                        rs.bytes[rover::slam::rec::kTopicTable + rover::slam::rec::kExploreTrace]) / 1e3 / secs
                                  : 0.0,
                         static_cast<unsigned long long>(rs.dropped), static_cast<unsigned long long>(rs.put_failures),
                         static_cast<unsigned long long>(rs.frames_no_pan), static_cast<double>(cpu.tv_sec) + static_cast<double>(cpu.tv_nsec) / 1e9,
                         secs > 0 ? 100.0 * (static_cast<double>(cpu.tv_sec) + static_cast<double>(cpu.tv_nsec) / 1e9) / secs : 0.0);
          });
          // rec/replay (rec_ring.hpp): a thread of its own, one query at a time, paced to 2 MB/s; it only reads the ring, so the live
          // messages never wait on a catch-up.
          if (rec_ring) {
            replay_thread = std::thread([&] {
              name_thread("rs-replay");
              rover::slam::rec::Pacer pacer;
              std::vector<unsigned char> out(rover::slam::rec::kReplyBufBytes);
              while (!rec_stop.load()) {
                std::optional<zenoh::Query> q = bus.take_replay_query();
                if (!q) {
                  sleep_for_ns(5000000);
                  continue;
                }
                const std::string payload = ZenohBus::query_payload(*q);
                rover::slam::rec::wire::Request req;
                if (!rover::slam::rec::wire::parse_request(reinterpret_cast<const unsigned char*>(payload.data()), payload.size(), &req)) continue;
                unsigned char hb[32];
                pb_out::Writer h(hb, sizeof hb);
                h.varint_field(1, static_cast<std::uint64_t>(wall_ns()));
                h.bool_field(2, robo::bus::clock_synced());
                std::size_t carried = 0;
                const std::size_t n = rec_ring->answer(req, hb, h.size(), out.data(), out.size(), &carried);
                if (n == 0) continue;
                const double wait = pacer.wait_s(static_cast<double>(boot_ns()) / 1e9, carried);
                if (wait > 0) sleep_for_ns(static_cast<std::int64_t>(wait * 1e9));
                if (ZenohBus::reply_map(*q, out.data(), n)) rec_ring->count_reply(carried);
              }
            });
          }
        }
      }
      // The map's id is on every pose from the start, so a console that has the pose has the map's name.
      PosePublisher pose(map_on ? o.map_id : std::string());
      std::unique_ptr<MapPublisher> map_pub;
      if (map_on) {
        map_pub.reset(new MapPublisher(o.map_id, parts.map.config.max_tiles, static_cast<std::int64_t>(o.map_full_s * 1e9),
                                       parts.map.config.cell_m));
        // the surface and stuck layers go out beside occupancy (docs/2026-12-07-layers-on-the-bus.md)
        if (parts.map.config.surface_layers) map_pub->set_layers(kAllLayers, parts.map.config.gain_lo, parts.map.config.gain_hi);
      }
      // A saved map's grid on request (MapRequest.saved_map, rover-bot#164: the console's join preview), read from its files on a thread of
      // its own (saved_map_answer.hpp): this thread only hands the query over, so the pose never waits on the card. At most 4 wait.
      std::mutex saved_mu;
      std::condition_variable saved_cv;   // a query queued, or the end: the thread sleeps on it, no polling
      std::deque<zenoh::Query> saved_queries;
      bool saved_stop = false;            // (under saved_mu, so the end's notify is never missed)
      std::thread saved_thread;
      const std::string saved_root = keep_on ? o.maps_dir : std::string();
      if (map_on) {
        saved_thread = std::thread([&] {
          name_thread("rs-savedmap");
          std::uint64_t saved_seq = 0;
          for (;;) {
            std::optional<zenoh::Query> q;
            {
              std::unique_lock<std::mutex> lock(saved_mu);
              saved_cv.wait(lock, [&] { return saved_stop || !saved_queries.empty(); });
              if (saved_stop) break;
              q.emplace(std::move(saved_queries.front()));
              saved_queries.pop_front();
            }
            const std::string payload = ZenohBus::query_payload(*q);
            MapRequest req;
            if (!decode_map_request(reinterpret_cast<const unsigned char*>(payload.data()), payload.size(), &req)) continue;
            const SavedMapAnswer a = answer_saved_map(
                saved_root, req, [&](const unsigned char* d, std::size_t n) { return ZenohBus::reply_map(*q, d, n); }, robo::bus::clock_synced(), wall_ns(),
                &saved_seq);
            // (the name is any bus client's: cut on a character and its control characters escaped, so it stays one line of the log)
            const std::string logged = saved_map_log_name(req.saved_map, req.saved_map_len);
            if (a.answered)
              std::fprintf(stderr, "roverslam: saved map '%s' (%s, revision %llu) sent on request: %zu tiles in %zu messages, %zu bytes, %.2f s\n",
                           logged.c_str(), a.map_id.c_str(), static_cast<unsigned long long>(a.revision), a.tiles, a.messages, a.bytes, a.seconds);
            else
              std::fprintf(stderr, "roverslam: a request for the saved map '%s' is not answered: %s\n", logged.c_str(), a.why.c_str());
          }
        });
      }
      // The driven path (MapTrail, rover-bot#163): off the mapper's thread, which only offers poses and copies a snapshot now and then.
      std::unique_ptr<trail_wire::TrailPublisher> trail_pub;
      if (map_on && slam.trail() != nullptr) trail_pub.reset(new trail_wire::TrailPublisher(o.map_id));
      pose.set_origin(origin, have_loaded);
      if (map_on) pose.set_shared_frame(slam.shared_frame());  // the same origin to begin with; a correction changes it
      CameraViewPublisher cam_view_pub;  // (the rover's camera is "mast" in Info.cameras)
      std::unique_ptr<StationPublisher> stn_pub;
      if (keep_on && slam.keep_msgs() != nullptr) {
        stn_pub.reset(new StationPublisher(o.map_id, url_base, camera_msg(core_conf, parts.core)));
        if (have_loaded) {
          std::vector<StationMsg> ms;
          for (const StationRow& r : loaded.info.stations) {
            StationMsg m;
            m.id = r.id;
            m.x = static_cast<float>(r.x);
            m.y = static_cast<float>(r.y);
            m.yaw = static_cast<float>(r.heading);
            m.stamp_ns = static_cast<std::uint64_t>(r.stamp_wall_ns);
            m.n_keyframes = static_cast<std::uint32_t>(std::min<std::size_t>(r.keyframe_ids.size(), kMaxStationKeyframeIds));
            for (std::uint32_t k = 0; k < m.n_keyframes; ++k) m.keyframe_ids[k] = r.keyframe_ids[k];
            m.var_x = static_cast<float>(r.cov[0]);
            m.var_y = static_cast<float>(r.cov[4]);
            ms.push_back(m);
          }
          LoadedKeyframes lk = loaded_keyframes(loaded.info, core_conf);
          stn_pub->load(ms, loaded.info.map_revision, std::move(lk.keyframes), std::move(lk.cameras));
        }
      }
      std::optional<zenoh::Query> kf_query;  // the query on map/keyframe being answered, a few keyframes a pass, and how far it is
      std::size_t kf_query_next = 0;
      bool synced = robo::bus::clock_synced();
      std::int64_t synced_at = boot_ns();
      for (;;) {
        // Read before the work: the pass after the stop was asked for still takes what the shutdown left in the queues.
        const bool stopping = bus_stop.load();
        const std::int64_t now = boot_ns();
        if (now - synced_at >= 1000000000) {  // the kernel's flag, a system call: once a second
          synced = robo::bus::clock_synced();
          synced_at = now;
          if (slam.explore() != nullptr) slam.explore()->set_synced(synced);
        }
        // The explorer's control messages (explore_service.hpp): each goes out as it was encoded.
        if (slam.explore() != nullptr) {
          SpscRing<ExploreOut>& q = slam.explore()->out();
          while (ExploreOut* m = q.front()) {
            if (m->kind == kOutStatus) bus.put_status(m->data, m->len);
            else if (m->kind == kOutCandidates) bus.put_candidates(m->data, m->len);
            else bus.put_control(m->kind == kOutIntent ? 3 : m->kind == kOutHome ? 4 : 1, m->data, m->len);
            q.pop();
          }
        }
        if (map_pub) {
          // The map first: a pose carries the revision of the last map message.
          map_pub->poll(*slam.map_tiles(), [&](const unsigned char* d, std::size_t n) { return bus.put_map(d, n); }, synced, now,
                        wall_ns());
          while (std::optional<zenoh::Query> q = bus.take_map_query()) {
            const std::string req = ZenohBus::query_payload(*q);
            MapRequest asked;
            if (decode_map_request(reinterpret_cast<const unsigned char*>(req.data()), req.size(), &asked) && asked.names_saved_map()) {
              {
                std::lock_guard<std::mutex> lock(saved_mu);  // (rs-savedmap answers it; one more than 4 waiting is not answered, the asker asks again)
                if (saved_queries.size() < 4) saved_queries.push_back(std::move(*q));
              }
              saved_cv.notify_one();
              continue;
            }
            map_pub->answer(reinterpret_cast<const unsigned char*>(req.data()), req.size(),
                            [&](const unsigned char* d, std::size_t n) { return ZenohBus::reply_map(*q, d, n); }, synced, now,
                            wall_ns());
          }
          pose.set_map_revision(map_pub->revision());
          if (trail_pub) {
            trail_pub->poll(*slam.trail(), [&](const unsigned char* d, std::size_t n) { return bus.put_trail(d, n); }, synced, now, wall_ns());
            while (std::optional<zenoh::Query> q = bus.take_trail_query())
              trail_pub->answer(*slam.trail(), [&](const unsigned char* d, std::size_t n) { return ZenohBus::reply_map(*q, d, n); }, synced, now, wall_ns());
          }
        }
        if (have_loaded && slam.explore() != nullptr) pose.set_unverified(slam.explore()->map_unverified_any());  // ends with a home fix or the operator's word
        if (stn_pub) {
          stn_pub->poll(*slam.keep_msgs(), [&](const unsigned char* d, std::size_t n) { return bus.put_stations(d, n); },
                        [&](const unsigned char* d, std::size_t n) { return bus.put_keyframe(d, n); }, synced, now, wall_ns());
          if (!kf_query) {
            kf_query = bus.take_keyframe_query();
            kf_query_next = 0;
            const std::string req = kf_query ? ZenohBus::query_payload(*kf_query) : std::string();
            // (with no HTTP endpoint the pictures' URLs would point at nothing: not answered)
            if (!http || !stn_pub->asks_for_this_map(reinterpret_cast<const unsigned char*>(req.data()), req.size())) kf_query.reset();
          }
          if (kf_query && stn_pub->answer_keyframes(&kf_query_next, kAnswerKeyframesPerPass,
                                                    [&](const unsigned char* d, std::size_t n) { return ZenohBus::reply_map(*kf_query, d, n); }, synced, wall_ns()))
            kf_query.reset();
        }
        if (pose_on) {
          pose.drain([&](FrameResult* r) { return slam.pop_pose(r); },
                     [&](const unsigned char* d, std::size_t n) { return bus.put_pose(d, n); }, synced);
        }
        if (slam.camera_view_ring() != nullptr) {  // what the camera believes it sees (camera_view_publisher.hpp)
          cam_view_pub.drain(slam.camera_view_ring(), [&](const unsigned char* d, std::size_t n) { return bus.put_camera_view(d, n); }, synced);
        }
        if (stopping) break;
        sleep_for_ns(5000000);
      }
      kf_query.reset();  // (an answer cut off by the stop ends here: the asker has what was sent)
      pose_stats = pose.stats();
      if (cam_view_pub.stats().published > 0) {
        const CameraViewStats& cv = cam_view_pub.stats();
        std::fprintf(stderr, "roverslam: camera view: %llu messages, %llu bytes each on average (largest %llu), encoded in %.1f us on average, %llu skipped\n",
                     static_cast<unsigned long long>(cv.published), static_cast<unsigned long long>(cv.bytes_sum / cv.published),
                     static_cast<unsigned long long>(cv.bytes_max), static_cast<double>(cv.encode_ns_sum) / 1e3 / static_cast<double>(cv.published),
                     static_cast<unsigned long long>(cv.skipped));
      }
      if (trail_pub && (trail_pub->stats().published > 0 || trail_pub->stats().answered > 0)) {
        const trail_wire::TrailPublisher::Stats& ts = trail_pub->stats();
        const std::uint64_t not_sent = ts.put_failures + ts.encode_failures;
        std::fprintf(stderr, "roverslam: trail: %llu pushed, %llu answered, %llu not sent, largest %llu bytes\n", static_cast<unsigned long long>(ts.published),
                     static_cast<unsigned long long>(ts.answered), static_cast<unsigned long long>(not_sent),
                     static_cast<unsigned long long>(ts.bytes_max));
      }
      if (stn_pub) {
        stn_pub_stats = stn_pub->stats();
        stn_pub_ran = true;
      }
      if (map_pub) {
        map_pub_stats = map_pub->stats();
        map_pub_ran = true;
      }
      {
        std::lock_guard<std::mutex> lock(saved_mu);
        saved_stop = true;
      }
      saved_cv.notify_all();
      if (saved_thread.joinable()) saved_thread.join();  // (an answer under way ends first: a few hundred ms of reading at most)
      saved_queries.clear();
      rec_stop.store(true);
      if (rec_thread.joinable()) rec_thread.join();
      if (replay_thread.joinable()) replay_thread.join();
      if (rec_ring) {
        const rover::slam::rec::RingStats rs = rec_ring->stats();
        std::fprintf(stderr,
                     "roverslam: ring: %zu bytes in %zu messages (%.1f s) of %zu; at most %zu bytes, %zu messages; %llu kept, %llu aged out, %llu dropped for room, "
                     "%llu too big to keep; %llu replies, %llu bytes\n",
                     rs.bytes, rs.entries, rec_ring->seconds(), rec_ring->capacity(), rs.peak_bytes, rs.peak_entries,
                     static_cast<unsigned long long>(rs.kept), static_cast<unsigned long long>(rs.dropped_old),
                     static_cast<unsigned long long>(rs.dropped_full), static_cast<unsigned long long>(rs.not_kept),
                     static_cast<unsigned long long>(rs.replies), static_cast<unsigned long long>(rs.reply_bytes));
      }
      sleep_for_ns(100000000);  // what was put last is on its way out of the session before it closes
      bus.close();
    });
  }
#else
  if (o.bus) std::fputs("roverslam: built without the bus: no State or commands (--no-bus)\n", stderr);
#endif

  // The filter's outputs: DIR/odom.csv when recording (columns in odom_csv.hpp), written from this thread
  // (rs-core hands its results over a queue and never waits for the disk).
  std::FILE* odom_file = nullptr;
  if (recording) {
    odom_file = std::fopen((o.record + "/odom.csv").c_str(), "w");
    if (odom_file != nullptr) rover::slam::odom_csv_header(odom_file);
    else std::fprintf(stderr, "roverslam: cannot write %s/odom.csv: %s\n", o.record.c_str(), std::strerror(errno));
  }
  rover::slam::FrameResult last_result;
  bool have_result = false;
  std::uint64_t tilt_trips_logged = 0;
  bool tilt_was_tilted = false;
  const auto drain_results = [&] {
    rover::slam::FrameResult r;
    char row[rover::slam::kOdomCsvRowMax];
    while (slam.pop_result(&r)) {
      const std::size_t row_n = rover::slam::odom_csv_format(row, sizeof row, r);  // (formatted once: the files and the bus)
      if (odom_file != nullptr) std::fwrite(row, 1, row_n, odom_file);
      std::string run_id;
      if (run_recorder) run_id = run_recorder->odom_text(r.t_ns, row, row_n);  // (into a run's recording while it is on)
      if (rec_on) {  // rec/table/odom, always; and the pan the fusion used, for the frame's row in rec/frames
        rec_pub.row(rover::slam::rec::kOdom, row, row_n, run_id);
        if (r.cam.pan_known) rec_pub.pan(r.t_ns, r.cam.pan_used_rad);
        else if (r.pan_valid) rec_pub.pan(r.t_ns, r.pan_deg * rover::slam::kPi / 180.0);
      }
      // The tilt watch (tilt_watch.hpp): every trip is said here, whoever is driving (a person's drive is flagged and logged, never acted on; the explorer
      // says what it does about one in its own line).
      if (r.tilt.trips > tilt_trips_logged) {
        tilt_trips_logged = r.tilt.trips;
        std::fprintf(stderr, "roverslam: tilted: the body left level by %.1f deg (pitch %+.1f nose down, roll %+.1f right side down), the pose says TILTED (slam_tilt_stop = %s)\n",
                     r.tilt.trip_deg, r.tilt.trip_pitch_down_deg, r.tilt.trip_roll_right_deg, o.tilt_mode.c_str());
      }
      if (tilt_was_tilted && !r.tilt.tilted) std::fputs("roverslam: tilted: the body is back near level\n", stderr);
      tilt_was_tilted = r.tilt.tilted;
      last_result = r;
      have_result = true;
    }
  };

  slam.start();
  pthread_sigmask(SIG_SETMASK, &old, nullptr);
  if (!o.quiet) {
    std::fprintf(stderr, "roverslam %s: %s%s%s, imu %s, bus %s, pose %s, decode %s, front end %s\n", ROVERSLAM_VERSION,
                 recording ? "recording to " : (run_recorder ? "recording each exploring run into " : "not recording"),
                 recording ? o.record.c_str() : (run_recorder ? runs_dir.c_str() : ""), "",
                 imu_status.c_str(), o.bus ? "on" : "off", pose_on ? "published" : "not published", decoder != nullptr ? "on" : "off",
                 frontend_on ? "on" : "off");
    if (frontend_on) std::fprintf(stderr, "roverslam: front end: %s, %d OpenCV threads\n", geometry_text(parts.core.camera).c_str(), o.cv_threads);
  }
  // The home marker, in a line of its own: whether this map's origin is the triangle, why, and what runs (the detector and the fix are on rs-map).
  if (!o.quiet) {
    if (slam.home() != nullptr)
      std::fprintf(stderr,
                   "roverslam: home marker: this map's origin IS the home marker (%s); detector %.1f frames a second at most, fix %s: N %d finds within %.2f s, "
                   "sharp under %.2f m/s and %.0f deg/s, point read by K %d, gate min(%.2f m, %.2f + %.0f sd + %.2f per m driven)\n",
                   home_why.c_str(), slam.home()->config().rate_hz, o.home_fix.c_str(), o.home_finds, slam.home()->config().fix.window_s,
                   slam.home()->config().fix.max_speed_mps, slam.home()->config().fix.max_turn_rad_s * 180.0 / kPi, o.home_point_finds,
                   slam.home()->config().fix.gate_cap_m, slam.home()->config().fix.gate_base_m, slam.home()->config().fix.gate_sigma_k,
                   slam.home()->config().fix.gate_per_m);
    else
      std::fprintf(stderr, "roverslam: home marker: this map's origin is NOT the home marker (%s)%s\n", home_why.empty() ? "no map" : home_why.c_str(),
                   home_map && home_mode == "off" ? "; slam_home_marker = off" : "");
  }
  // The rectangles the rover keeps out of this run, as they were given (they hold whether or not the explorer is on).
  if (!off_limits_from.empty())
    std::fprintf(stderr, "roverslam: off limits: %zu rectangle%s the rover keeps out of, as the continued map %s saved them (they win over the %s)\n",
                 o.explore_cfg.off_limits.size(), o.explore_cfg.off_limits.size() == 1 ? "" : "s", off_limits_from.c_str(),
                 o.off_limits_text.empty() ? "configured none" : ("configured " + o.off_limits_text).c_str());
  else if (o.explore_cfg.off_limits.size() > 0)
    std::fprintf(stderr, "roverslam: off limits: %zu rectangle%s the rover keeps out of, as given: %s\n", o.explore_cfg.off_limits.size(),
                 o.explore_cfg.off_limits.size() == 1 ? "" : "s", o.off_limits_text.c_str());

  // Wait for the end: a signal, the time, or a recording that failed.
  const std::int64_t t_end = o.seconds > 0 ? t_start + static_cast<std::int64_t>(o.seconds * 1e9) : 0;
  std::int64_t next_status = o.status_s > 0 ? t_start + static_cast<std::int64_t>(o.status_s * 1e9) : 0;
  std::uint64_t last_frames = 0;
  bool bus_required_and_failed = false;
  bool restart_for_new_map = false;
  bool sim_hang_due = sim_imu && imu != nullptr;  // TWIN ONLY: --sim-imu-hang counts from the first run's beginning
  while (g_signal == 0) {
    const std::int64_t now = boot_ns();
    if (t_end != 0 && now >= t_end) break;
    if (sim_hang_due && slam.explore() != nullptr && !slam.explore()->quiescent()) {
      sim_hang_due = false;
      imu->hang_at(now + static_cast<std::int64_t>(o.sim_imu_hang_s * 1e9));
      std::fprintf(stderr, "roverslam: TWIN: a run began: the simulated IMU's bus hangs in %.1f s\n", o.sim_imu_hang_s);
    }
    if (o.require_bus && bus_failed.load()) {
      std::fprintf(stderr, "roverslam: the bus session could not be opened (%s); exiting for the service manager to restart\n",
                   bus_error.c_str());
      bus_required_and_failed = true;
      break;
    }
    if (o.explore_exit && slam.explore() != nullptr && slam.explore()->ended()) {
      sleep_for_ns(500000000);  // what the run sent last (RELEASE) is on its way out of the session
      break;
    }
    if (slam.explore() != nullptr && slam.explore()->restart_requested()) {
      // A new map or a saved one was asked for (MapCommand NEW_MAP, LOAD_MAP): end as for a signal (the map is saved at the end), with a
      // code that the service manager restarts (roverslam.service has Restart=on-failure); the next start reads the marker in the maps'
      // directory.
      sleep_for_ns(1000000000);  // the answer (in the status) is on its way out of the session
      std::fputs("roverslam: ending for a new map or a saved one (exit code 75: the service manager starts it again)\n", stderr);
      restart_for_new_map = true;
      break;
    }
    if (slam.recorder_stats().failed.load()) {
      std::fprintf(stderr, "roverslam: the recording failed: %s\n", writer.error().c_str());
      break;
    }
    drain_results();
    if (next_status != 0 && now >= next_status) {
      const Summary s = slam.summary();
      if (!o.quiet && have_result) {
        const rover::slam::OdomOut& od = last_result.odom;
        std::fprintf(stderr, "roverslam: odometry: x %.3f m, y %.3f m, heading %.1f deg (+-%.1f), speed %.3f m/s, gains %.3f/%.3f, position sd %.2f m%s%s%s%s%s\n",
                     od.x, od.y, od.heading * 180.0 / rover::slam::kPi, std::sqrt(od.pose_cov[8]) * 180.0 / rover::slam::kPi, od.v,
                     od.gain_l, od.gain_r, std::sqrt(std::fmax(od.pose_cov[0], od.pose_cov[4])), (od.flags & rover::slam::kFlagStuck) ? " STUCK" : "",
                     (od.flags & rover::slam::kFlagSlip) ? " SLIP" : "", (od.flags & rover::slam::kFlagVisionLost) ? " VISION_LOST" : "",
                     (od.flags & rover::slam::kFlagLost) ? " LOST" : "", (od.flags & rover::slam::kFlagUncertain) ? " UNCERTAIN" : "");
      }
      if (!o.quiet && slam.home() != nullptr) {
        const HomeService::Totals ht = slam.home()->totals();
        std::fprintf(stderr, "roverslam: home marker: detector %llu runs (%llu frames skipped late, %llu busy), %llu finds, fixes applied %llu (last %.0f mm), refused: gate %llu, disagree %llu\n",
                     static_cast<unsigned long long>(ht.runs), static_cast<unsigned long long>(ht.skipped_late), static_cast<unsigned long long>(ht.skipped_busy),
                     static_cast<unsigned long long>(ht.fix.finds), static_cast<unsigned long long>(ht.fix.fixes_applied), ht.fix.last_err_m * 1000.0,
                     static_cast<unsigned long long>(ht.fix.refused_gate), static_cast<unsigned long long>(ht.fix.refused_disagree));
      }
      if (!o.quiet) {
        std::fprintf(stderr,
                     "roverslam: %.0f s: frames %llu (+%llu, written %llu, dropped %llu), imu %llu (written %llu, dropped %llu), "
                     "bus %llu (written %llu)\n",
                     static_cast<double>(now - t_start) / 1e9, static_cast<unsigned long long>(s.frames_received),
                     static_cast<unsigned long long>(s.frames_received - last_frames),
                     static_cast<unsigned long long>(s.rec_frames_written),
                     static_cast<unsigned long long>(s.frames_dropped_recorder),
                     static_cast<unsigned long long>(s.imu_samples), static_cast<unsigned long long>(s.rec_imu_written),
                     static_cast<unsigned long long>(s.imu_dropped_recorder),
                     static_cast<unsigned long long>(s.bus_received), static_cast<unsigned long long>(s.rec_bus_written));
      }
      last_frames = s.frames_received;
      next_status += static_cast<std::int64_t>(o.status_s * 1e9);
    }
    sleep_for_ns(100000000);
  }

  // Stop in order: the producers, then the core, the mapper and the recorder, which drain, and last the bus
  // thread, which makes one more pass after being told so, to put the last pose and the map's last batch. (The
  // bus's callbacks go on filling queues whose readers have ended: a full queue drops, nothing waits.)
  slam.stop();
  // A bus thread that stop() had to leave behind (stuck in the kernel) will one day return into objects on this stack: so this process never unwinds
  // it. `leave(code)` ends it with `code` and no destructors, once what this run owes (the map, the recording, the summary) has been written.
  const auto leave = [&slam](int code) -> int {
    if (slam.abandoned_threads() == 0) return code;
    std::fprintf(stderr, "roverslam: ending without unwinding: %d bus thread(s) are stuck in the kernel (exit %d)\n", slam.abandoned_threads(), code);
    std::fflush(nullptr);
    std::_Exit(code);
  };
  drain_results();  // (the last rows, before the bus thread's last pass puts them)
  bus_stop.store(true);
  if (bus_thread.joinable()) bus_thread.join();
  drain_results();
  if (slam.explore() != nullptr && slam.explore()->explorer() != nullptr) {  // (a run was made: by --explore or the console)
    const Explorer& ex = *slam.explore()->explorer();
    const ExploreStats& es = ex.stats();
    float fl[4];
    ex.floors(fl);
    std::fprintf(stderr,
                 "roverslam: explore: %s (%s); path %.1f m, %llu plans (max %.1f ms), %llu legs (%llu done), %llu stations, %llu stucks, "
                 "%llu range stops, %llu map abandons, %llu lost stops, %llu pivot stalls, %llu no progress, %llu creep ticks, %llu intents; "
                 "control messages dropped %llu; breakaways %llu, blocked legs %llu, floors fwd %.2f rev %.2f left %.2f right %.2f; "
                 "range sensor %s, %llu range stops by the camera\n",
                 ex.ended() ? "ended" : "did not end", ex.reason(), es.path_m, static_cast<unsigned long long>(es.plans),
                 static_cast<double>(es.plan_ns_max) / 1e6, static_cast<unsigned long long>(es.legs),
                 static_cast<unsigned long long>(es.legs_done), static_cast<unsigned long long>(es.stations),
                 static_cast<unsigned long long>(es.stucks), static_cast<unsigned long long>(es.range_stops),
                 static_cast<unsigned long long>(es.map_abandons), static_cast<unsigned long long>(es.lost_stops),
                 static_cast<unsigned long long>(es.pivot_stalls), static_cast<unsigned long long>(es.no_progress),
                 static_cast<unsigned long long>(es.creep_ticks), static_cast<unsigned long long>(es.intents),
                 static_cast<unsigned long long>(slam.explore()->out_dropped()), static_cast<unsigned long long>(es.breakaways),
                 static_cast<unsigned long long>(es.blocked_legs), static_cast<double>(fl[0]), static_cast<double>(fl[1]),
                 static_cast<double>(fl[2]), static_cast<double>(fl[3]), o.tof ? "tof" : o.range_none ? "camera" : "sonar",
                 static_cast<unsigned long long>(es.range_stops_camera));
    if (o.range_none)
      std::fprintf(stderr,
                   "roverslam: explore: camera rate: %llu forward looks (of %llu stations), %llu frontiers given up, %llu retry passes, %llu camera stops not "
                   "counted as aborted legs, %llu runs ended with open floor not certified (%d frontiers), %llu start stops (no back-off, no sweep: %llu quick "
                   "stations), %llu second looks\n",
                   static_cast<unsigned long long>(es.fwd_stations), static_cast<unsigned long long>(es.stations),
                   static_cast<unsigned long long>(es.giveups), static_cast<unsigned long long>(es.retry_passes),
                   static_cast<unsigned long long>(es.camera_stops_not_aborted), static_cast<unsigned long long>(es.uncertified_ends), es.frontiers_left,
                   static_cast<unsigned long long>(es.camera_start_stops), static_cast<unsigned long long>(es.quick_stations),
                   static_cast<unsigned long long>(es.second_looks));
    if (o.tof && slam.map_worker() != nullptr && slam.map_worker()->mapper().tof_layer() != nullptr) {
      const TofStats& ts = slam.map_worker()->mapper().tof_layer()->stats();
      const double n = ts.timed > 0 ? static_cast<double>(ts.timed) : 1.0;
      std::fprintf(stderr,
                   "roverslam: explore: time-of-flight: %llu frames given, %llu on the map (%llu blinded, no pose %llu, turning %llu, uncertain %llu, "
                   "dropped %llu), %llu range stops by the sensor (%llu drops; %llu frames judged older than fresh_s by their read), %llu camera feet it took over; "
                   "columns: %llu hit, %llu drop, %llu free only; "
                   "zones: %llu floor, %llu obstacle, %llu overhead, %llu drop, %llu none, %llu bad; %.1f us a frame (max %.1f us)\n",
                   static_cast<unsigned long long>(slam.tof_frames()), static_cast<unsigned long long>(ts.used), static_cast<unsigned long long>(ts.blind),
                   static_cast<unsigned long long>(ts.skip_no_pose), static_cast<unsigned long long>(ts.skip_turn),
                   static_cast<unsigned long long>(ts.skip_uncertain), static_cast<unsigned long long>(slam.tof_frames_dropped()),
                   static_cast<unsigned long long>(es.range_stops_tof), static_cast<unsigned long long>(es.tof_drop_stops),
                   static_cast<unsigned long long>(es.tof_frames_old_at_judge),
                   static_cast<unsigned long long>(es.tof_corroborated), static_cast<unsigned long long>(ts.columns_hit),
                   static_cast<unsigned long long>(ts.columns_drop), static_cast<unsigned long long>(ts.columns_free_only),
                   static_cast<unsigned long long>(ts.zones_floor), static_cast<unsigned long long>(ts.zones_obstacle),
                   static_cast<unsigned long long>(ts.zones_overhead), static_cast<unsigned long long>(ts.zones_drop),
                   static_cast<unsigned long long>(ts.zones_none), static_cast<unsigned long long>(ts.zones_bad),
                   static_cast<double>(ts.ns_sum) / n / 1e3, static_cast<double>(ts.ns_max) / 1e3);
    }
    std::fprintf(stderr, "roverslam: explore: gyro: held the wheels %llu times for %.1f s in all; away %.0f %% of the wanted driving at the end\n",
                 static_cast<unsigned long long>(es.gyro_holds), es.gyro_hold_s, 100.0 * ex.gyro_away_share());
  }
  if (slam.floor_feed() != nullptr && slam.map_worker() != nullptr && slam.map_worker()->mapper().floor() != nullptr && !o.quiet) {
    const FloorStats& fs = slam.map_worker()->mapper().floor()->stats();
    const FloorFeedStats& ff = slam.floor_feed()->stats();
    std::fprintf(stderr,
                 "roverslam: camera floor: %llu frames taken, %llu followed and put on the map, skipped: no pose %llu, lost %llu, blur %llu, no model %llu, model "
                 "mismatch %llu; %llu dropped by the ring, %llu decode failures\n",
                 static_cast<unsigned long long>(ff.taken), static_cast<unsigned long long>(fs.used), static_cast<unsigned long long>(fs.skip_no_pose),
                 static_cast<unsigned long long>(fs.skip_lost), static_cast<unsigned long long>(fs.skip_blur), static_cast<unsigned long long>(fs.skip_no_model),
                 static_cast<unsigned long long>(fs.skip_mismatch), static_cast<unsigned long long>(slam.floor_frames_dropped()),
                 static_cast<unsigned long long>(ff.decode_failures));
  }
  if (!o.map_dump.empty() && slam.map_worker() != nullptr) {
    const Mapper& mp = slam.map_worker()->mapper();
    FileMapSink sink(o.map_dump, mp.config().cell_m);
    dump_grid(mp, &sink);
    // The surface and stuck layers go beside it, in the same files, in DIR/surface and DIR/stuck (not on the bus: see the record).
    for (int layer = 0; layer < 2; ++layer) {
      const rover::TileGrid* g = layer == 0 ? mp.surface_grid() : mp.stuck_grid();
      if (g == nullptr || g->tiles() == 0) continue;
      FileMapSink ls(o.map_dump + (layer == 0 ? "/surface" : "/stuck"), mp.config().cell_m);
      g->for_each_tile([&](int tx, int ty, const std::int8_t* cells) { ls.on_tile(tx, ty, g->tile_revision(tx, ty), cells); });
      ls.on_published(g->revision(), MapBounds());
      if (!ls.ok()) std::fprintf(stderr, "roverslam: could not write the %s layer to %s\n", layer == 0 ? "surface" : "stuck", o.map_dump.c_str());
    }
    if (o.range_none && !o.quiet) {
      // What the camera certified (free, at -8 or below), what it holds back (far floor, -7 to -5: seen but not yet confirmed from nearer), walls.
      std::uint64_t free_c = 0, held_c = 0, occ_c = 0;
      mp.grid().for_each_tile([&](int, int, const std::int8_t* cells) {
        for (std::size_t k = 0; k < rover::TileGrid::kTileCells; ++k) {
          const std::int8_t v = cells[k];
          if (v <= -8) ++free_c;
          else if (v <= -5) ++held_c;
          else if (v >= 8) ++occ_c;
        }
      });
      std::fprintf(stderr, "roverslam: map cells: %llu free (%.2f m2), %llu held back (far floor, never confirmed), %llu wall\n",
                   static_cast<unsigned long long>(free_c), static_cast<double>(free_c) * 0.0025, static_cast<unsigned long long>(held_c),
                   static_cast<unsigned long long>(occ_c));
    }
    if (!sink.ok()) std::fprintf(stderr, "roverslam: could not write the map to %s\n", o.map_dump.c_str());
    else if (!o.quiet) std::fprintf(stderr, "roverslam: map dump: %llu tiles, revision %llu, in %s\n", static_cast<unsigned long long>(sink.tiles_written()),
                                    static_cast<unsigned long long>(mp.grid().revision()), o.map_dump.c_str());
  } else if (!o.map_dump.empty()) {
    std::fputs("roverslam: --map-dump needs the map (the bus on, no --no-map)\n", stderr);
  }
  if (odom_file != nullptr) std::fclose(odom_file);
  const std::int64_t t_stop = boot_ns();
  const double duration_s = static_cast<double>(t_stop - t_start) / 1e9;

  Summary s = slam.summary();
  s.frontend_threads = o.cv_threads;
  s.pose_on = pose_on && bus_ok.load();
  s.pose = pose_stats;
  s.pose_dropped_queue = slam.poses_dropped();
  s.map_published = map_pub_ran;
  s.map_pub = map_pub_stats;
  KeyValues kv = summary_pairs(s, duration_s, writer.bytes_written());
  if (o.bus && !bus_ok.load()) kv.emplace_back("bus_status", bus_error.empty() ? "not opened" : "unavailable: " + bus_error);
  if (http) http->stop();
  if (slam.keeper() != nullptr) {
    const KeeperStats& k = slam.keeper()->stats();
    const auto num = [](std::uint64_t v) { return std::to_string(v); };
    const auto ms = [](std::int64_t ns) { return std::to_string(static_cast<double>(ns) / 1e6); };
    kv.emplace_back("map_id", o.map_id);
    const bool unverified_at_end = slam.explore() != nullptr ? slam.explore()->map_unverified_any() : parts.explore.map_unverified;
    kv.emplace_back("map_start", map_start_label(have_loaded, start_word, unverified_at_end));
    kv.emplace_back("stations", num(k.stations));
    if (slam.stations() != nullptr) {
      const StationStats& ss = slam.stations()->stats();
      kv.emplace_back("station_repeats", num(ss.repeats));
      kv.emplace_back("station_stops_without_sweep", num(ss.rests_no_sweep));
    }
    kv.emplace_back("keyframes", num(k.keyframes));
    kv.emplace_back("view_keyframes", num(k.views));  // single views kept while no run was on (view_keyframe.hpp)
    kv.emplace_back("view_keyframes_no_frame", num(k.views_no_frame));
    kv.emplace_back("keyframe_features_mean", k.keyframes != 0 ? num(k.features_sum / k.keyframes) : "0");
    kv.emplace_back("keyframe_jpeg_bytes_mean", k.keyframes != 0 ? num(k.jpeg_bytes_sum / k.keyframes) : "0");
    kv.emplace_back("keyframe_decode_ms_max", ms(k.decode_ns_max));
    kv.emplace_back("keyframe_orb_ms_max", ms(k.describe_ns_max));
    kv.emplace_back("keyframe_orb_ms_mean", k.keyframes != 0 ? ms(k.describe_ns_sum / static_cast<std::int64_t>(k.keyframes)) : "0");
    kv.emplace_back("station_work_ms_max", ms(k.station_ns_max));
    kv.emplace_back("map_saves", num(k.saves));
    kv.emplace_back("map_saves_while_driving", num(k.drive_commits));  // the 30 s interval's (station_keeper.hpp)
    kv.emplace_back("map_settle_saves", num(k.settle_saves));          // the rover came to rest after a move: a revision and its rest record
    kv.emplace_back("map_rest_records", num(k.rest_records));
    kv.emplace_back("map_save_failures", num(k.save_failures));
    kv.emplace_back("map_save_ms_max", ms(k.save_ns_max));
    kv.emplace_back("map_save_bytes_last", num(k.save_bytes_last));
    kv.emplace_back("keyframe_frames_dropped", num(k.frames_too_big));
    if (!slam.keeper()->last_error().empty()) kv.emplace_back("map_save_error", slam.keeper()->last_error());
    if (o.corrections) {
      const LiveCorrector* lc = slam.keeper()->live();
      kv.emplace_back("corrections_on", lc != nullptr ? "1" : "0");
      kv.emplace_back("corrections_mode", o.corrections_shadow ? "shadow" : "on");
      kv.emplace_back("corrections", num(k.corrections));
      kv.emplace_back("correction_redraw_failures", num(k.redraw_failures));
      kv.emplace_back("correction_announce_dropped", num(k.announce_dropped));
      if (lc != nullptr) {
        const LiveCorrector::Stats& cs = lc->stats();
        kv.emplace_back("correction_stations", num(cs.stations));
        kv.emplace_back("correction_candidates", num(cs.candidates));
        kv.emplace_back("correction_pair_matches", num(cs.matched));
        kv.emplace_back("correction_pair_refused", num(cs.pair_refused));
        kv.emplace_back("correction_edges", num(cs.edges));
        kv.emplace_back("correction_edges_rejected_now", num(cs.rejected));
        kv.emplace_back("correction_agree_refused", num(cs.agree_refused));
        kv.emplace_back("correction_solves", num(cs.solves));
        kv.emplace_back("correction_redraws", num(cs.redraws));
        const Pose2 c = lc->correction();
        kv.emplace_back("correction_c", std::to_string(c.x) + " " + std::to_string(c.y) + " " + std::to_string(c.h));
        if (lc->config().corr.fix.enabled) {
          kv.emplace_back("pose_fix_mode", o.pose_fix);
          kv.emplace_back("pose_fix_offered", num(cs.fix_offered));
          kv.emplace_back("pose_fix_passed", num(cs.fix_passed));
          kv.emplace_back("pose_fix_posted", num(cs.fix_posted));
          for (int r = 0; r < LiveCorrector::Stats::kReasons; ++r)
            if (cs.reason[r] != nullptr) kv.emplace_back(std::string("pose_fix_refused: ") + cs.reason[r], num(cs.reason_n[r]));
          const FixSlot::Counts fc = slam.fix_slot()->counts();
          kv.emplace_back("pose_fix_applied", num(fc.applied));
          kv.emplace_back("pose_fix_gated_by_filter", num(fc.gated));
          kv.emplace_back("pose_fix_heading_used", num(fc.heading_used));
          kv.emplace_back("pose_fix_dropped", num(fc.dropped));
          kv.emplace_back("pose_fix_uncertain_cleared", num(fc.uncertain_cleared));
          kv.emplace_back("pose_fix_lost_cleared", num(fc.lost_cleared));
        }
      }
    }
  }
  kv.emplace_back("home_marker_map", slam.home() != nullptr ? "1" : "0");
  if (slam.home() != nullptr) {
    kv.emplace_back("home_fix_mode", o.home_fix);
    for (const auto& p : slam.home()->counters()) kv.emplace_back(p.first, p.second);
    const FixSlot::Counts fc = slam.fix_slot()->counts();
    kv.emplace_back("home_filter_fix_applied", std::to_string(fc.applied));
    kv.emplace_back("home_filter_fix_gated", std::to_string(fc.gated));
  }
  if (http) {
    const HttpStats& h = http->stats();
    kv.emplace_back("http_served", std::to_string(h.served.load()));
    kv.emplace_back("http_not_found", std::to_string(h.not_found.load()));
  }
  if (stn_pub_ran) {
    kv.emplace_back("station_graph_messages", std::to_string(stn_pub_stats.graph_messages));
    kv.emplace_back("keyframe_messages", std::to_string(stn_pub_stats.keyframes));
    kv.emplace_back("keyframe_queries_answered", std::to_string(stn_pub_stats.answers));
    kv.emplace_back("keyframes_answered", std::to_string(stn_pub_stats.answered_keyframes));
  }
  if (recording) {
    // bytes_written counts what the recording holds before these closing lines; they are a few KB.
    writer.meta("stopped_boot_ns", std::to_string(t_stop));
    for (const auto& p : kv) writer.meta(p.first, p.second);
    writer.close();
  }
  if (run_recorder) {  // a run that was on when the service stopped: its recording closes now, with how it ended
    run_recorder->finish();
    writer.close();
    if (writer.open_failures() != 0 || writer.write_failures() != 0)
      std::fprintf(stderr, "roverslam: %llu run recording(s) could not be opened, %llu stopped on a write error (last: %s)\n",
                   static_cast<unsigned long long>(writer.open_failures()), static_cast<unsigned long long>(writer.write_failures()),
                   writer.last_error().c_str());
  }
  std::fprintf(stderr, "roverslam: stopped after %.1f s%s%s\n", duration_s, recording ? ", recording in " : "",
               recording ? o.record.c_str() : "");
  print_summary(stderr, kv);

  if (s.frames_received == 0) {
    std::fputs("roverslam: WARNING: no frame was received: is rovercam running and the URL right?\n", stderr);
  }
  if (o.bus && s.bus_received == 0) {
    std::fputs("roverslam: WARNING: no message came from the bus: is roverd running?\n", stderr);
  }
  if (s.rec_failed) {
    std::fprintf(stderr, "roverslam: the recording failed: %s\n", writer.error().c_str());
    return leave(4);
  }
  if (bus_required_and_failed) return leave(1);
  return leave(restart_for_new_map ? 75 : 0);  // 75 = EX_TEMPFAIL: not an error, a restart that was asked for
}
