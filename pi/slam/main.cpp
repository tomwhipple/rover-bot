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
// It runs as a service on the Pi (pi/roverslam.service, installed by make deploy): no recording, the bus
// required. One process owns the IMU's I2C bus: a second refuses to start (make slam-record stops the
// service, records, and starts it again).
#include <pthread.h>
#include <signal.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>

#include "../rover_conf.hpp"
#include "../vision/recording.hpp"
#include "boot_clock.hpp"
#include "frame_source.hpp"
#include "map_files.hpp"
#include "odom_csv.hpp"
#include "pose_publisher.hpp"
#include "single_owner.hpp"
#include "slam_app.hpp"
#include "slam_config.hpp"
#include "summary.hpp"

#if defined(ROVERSLAM_HAVE_OPENCV)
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

volatile std::sig_atomic_t g_signal = 0;
void on_signal(int) { g_signal = 1; }

// The IMU on the Pi's I2C bus; its pauses are on the boot clock.
class PiImuBus : public rover::bno08x::LinuxI2c {
 public:
  void sleep_until(std::int64_t t_ns) { sleep_until_boot(t_ns); }
};

struct Options {
  std::string url;
  std::string record;
  bool no_record = false;
  double seconds = 0;
  bool decode = true;
  bool frontend = true;
  int cv_threads = 2;
  bool imu = true;
  bool bus = true;
  bool pose = true;         // publish the pose on the bus (needs the bus)
  bool map = true;          // run the sonar mapper and publish its tiles on the bus (needs the bus)
  std::string map_id;       // the map's id on the bus (default map-YYYYMMDD-HHMMSS, UTC, at start)
  double map_full_s = 60;   // a full map on the bus this often
  std::string map_dump;     // at the end, write the map's tiles to this directory (slam-replay --map's files)
  bool require_bus = false; // exit 1 when the bus session cannot be opened (the service: systemd then restarts it)
  bool quiet = false;
  double status_s = 10;
  std::string robot_id = "rover";
  std::string connect = "tcp/127.0.0.1:7447";
  std::string imu_dev;
  int imu_addr = 0x4B;
  std::uint32_t grv_us = 0, gyro_us = 0, accel_us = 0;
  double poll_ms = 4;
  bool keep_imu = false;
  // The explorer (explore_service.hpp): off unless --explore is given, and never set by /etc/rover.conf, so the
  // service on the Pi does not drive by itself.
  bool explore = false;
  bool explore_exit = false;
  std::string explore_trace;
  ExploreConfig explore_cfg;
};

const char* const kUsage =
    "usage: roverslam [--record DIR] [--seconds N] [options]\n"
    "       roverslam --version | --help\n"
    "Takes in the camera's frames, the IMU's reports and the rover's State and commands, each with its\n"
    "boot-clock time, runs the odometry filter and publishes its pose on the bus (robot/<id>/pose, once for\n"
    "each frame). With --record it also records what it took in (every frame as received, no re-encoding).\n"
    "Only one roverslam may use the IMU: the service holds it (make slam-record stops the service first).\n"
    "\n"
    "  --record DIR        write a recording to DIR (created; it must not hold one)\n"
    "  --no-record         record nothing, even if slam_record_dir is set in /etc/rover.conf\n"
    "  --seconds N         stop after N seconds (default: until SIGINT or SIGTERM)\n"
    "  --url URL           the camera's stream (default http://127.0.0.1:<stream_port>/mast.mjpg)\n"
    "  --no-decode         do not decode frames (the core sees none): recording only\n"
    "  --no-frontend       decode frames but do not track them (the camera front end is off)\n"
    "  --cv-threads N      OpenCV's threads (default slam_cv_threads, 2; 0 = the calling thread alone)\n"
    "  --no-imu            no IMU\n"
    "  --imu-dev PATH      the IMU's I2C device (default slam_imu_dev, /dev/i2c-1)\n"
    "  --imu-addr N        its address (default slam_imu_addr, 0x4B)\n"
    "  --imu-rate HZ       the three reports' rate (default slam_imu_hz, 100); 0 = no IMU\n"
    "  --imu-grv-rate HZ, --imu-gyro-rate HZ, --imu-accel-rate HZ   one report's rate (0 turns it off)\n"
    "  --imu-poll-ms MS    the IMU poll period (default 4)\n"
    "  --imu-keep          leave the IMU's reports on at the end\n"
    "  --no-bus            no State or commands from the bus (and so no pose published)\n"
    "  --no-pose           do not publish the pose\n"
    "  --no-map            do not run the sonar mapper (no map/tiles, and the pose's map_id stays empty)\n"
    "  --map-id ID         the map's id on the bus (default map-<UTC date>-<time> at start)\n"
    "  --map-full S        publish the whole map every S seconds (default 60; the schema's)\n"
    "  --map-dump DIR      at the end write the map's tiles to DIR in slam-replay --map's files (a debugging dump)\n"
    "  --require-bus       exit 1 at once when the bus session cannot be opened (the service's setting)\n"
    "  --robot-id ID       the robot's id on the bus (default rover)\n"
    "  --bus-connect EP    zenoh endpoint to connect to (default tcp/127.0.0.1:7447, roverd's; the\n"
    "                      environment's ROBO_ZENOH_CONNECT wins)\n"
    "  --explore           EXPLORE: take control of the robot as an agent (only when it is free) and drive it round the room by\n"
    "                      itself, stop-and-sweep, until nothing reachable is left to see or a limit is reached; then HOME and\n"
    "                      RELEASE. Off by default and never switched on by a setting. A person taking control or pressing\n"
    "                      Stop ends it at once. Needs the bus and the map. THE ROVER MOVES: a person must be there.\n"
    "  --explore-box X0,Y0,X1,Y1   the area, metres in the map frame (origin where the rover started, x ahead, y left;\n"
    "                      default -3,-3,3,3): nothing outside it is planned, and the rover keeps 0.1 m inside its edge\n"
    "  --explore-time S    the run's time limit (default 600)\n"
    "  --explore-path M    the run's distance limit, metres of path (default 40)\n"
    "  --explore-speed V   the cruise speed, m/s (default 0.15; the creep is 0.06)\n"
    "  --explore-leg M     the longest leg, metres (default 1.0)\n"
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

// Fills o from the arguments over the settings in conf; false (a usage error) when an argument is
// wrong.
bool parse(int argc, char** argv, const rover_conf::Conf& conf, Options* o) {
  o->url = conf.at("slam_stream_url");
  if (o->url.empty()) o->url = "http://127.0.0.1:" + conf.at("stream_port") + "/mast.mjpg";
  o->imu_dev = conf.at("slam_imu_dev");
  o->imu_addr = std::stoi(conf.at("slam_imu_addr"));
  o->cv_threads = std::stoi(conf.at("slam_cv_threads"));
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
    } else if (a == "--no-pose") {
      o->pose = false;
    } else if (a == "--no-map") {
      o->map = false;
    } else if (a == "--map-full") {
      const char* v = val();
      double d;
      if (v == nullptr || !to_double(v, &d) || d < 1) return false;
      o->map_full_s = d;
    } else if (a == "--explore") {
      o->explore = true;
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
        if (std::strlen(v) > kMaxMapIdBytes) return false;
        o->map_id = v;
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
  if (o.record.empty() && !o.no_record && !conf.at("slam_record_dir").empty()) {
    o.record = conf.at("slam_record_dir") + "/" + stamp_utc();
  }
  if (o.no_record) o.record.clear();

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
  rover::RecordingWriter writer;
  if (!o.record.empty()) {
    if (!writer.open(o.record, err)) {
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
  PiImuBus imu_bus;
  PiImuBus* imu = nullptr;
  DeviceLock imu_lock;  // held for the run: one roverslam on the IMU's bus (single_owner.hpp)
  std::string imu_status = "off";
  if (o.imu) {
    if (imu_bus.open(o.imu_dev.c_str(), o.imu_addr)) {
      std::string lock_err;
      if (!imu_lock.acquire(o.imu_dev, &lock_err)) {
        std::fprintf(stderr, "roverslam: %s\n", lock_err.c_str());
        return 1;
      }
      imu = &imu_bus;
      imu_status = "on";
    } else {
      imu_status = std::string("unavailable: cannot open ") + o.imu_dev + " at " + std::to_string(o.imu_addr) + ": " +
                   std::strerror(errno);
      std::fprintf(stderr, "roverslam: warning: no IMU (%s)\n", imu_status.c_str());
    }
  }

  Parts parts;
  parts.url = url;
  parts.decoder = decoder;
  parts.core = core_config_from(conf);

  // The sonar map: made from the filter's poses and every State (map_service.hpp), on a thread of its own, and
  // published on the bus. It needs the bus (State is the sonar and the pan). Its id names the map on the bus:
  // a new run is a new map until the maps are saved and loaded (rover-bot#44).
  const bool map_on = o.map && o.bus;
  if (o.map_id.empty()) o.map_id = "map-" + stamp_utc();
  parts.map.enabled = map_on;
  parts.map.publish = map_on;
  parts.map.config = map_config_from(parts.core);

  // The explorer: only when asked, and only with the bus (it is a controller) and the map (it plans on it).
  if (o.explore) {
    if (!map_on) {
      std::fputs("roverslam: --explore needs the bus and the map (no --no-bus, no --no-map)\n", stderr);
      return 2;
    }
    parts.explore.enabled = true;
    parts.explore.exit_when_done = o.explore_exit;
    parts.explore.config = o.explore_cfg;
    parts.explore.config.track_m = parts.core.odom.track_m;
    parts.explore.trace_path = o.explore_trace;
  }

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
  parts.imu.game_rotation_us = o.grv_us;
  parts.imu.gyro_us = o.gyro_us;
  parts.imu.accel_us = o.accel_us;
  parts.imu.poll_ns = static_cast<std::int64_t>(o.poll_ms * 1e6);
  parts.imu_keep_on = o.keep_imu;

  Slam<rover::RecordingWriter, PiImuBus> slam(parts, recording ? &writer : nullptr, imu);

  // The recording's first meta lines, on disk before anything runs, so that a run that dies leaves
  // them.
  const std::int64_t t_start = boot_ns();
  if (recording) {
    writer.meta("roverslam", ROVERSLAM_VERSION);
    writer.meta("host", hostname());
    writer.meta("started_boot_ns", std::to_string(t_start));
    writer.meta("started_wall_ns", std::to_string(wall_ns()));
    writer.meta("stream_url", o.url);
    writer.meta("imu_status", imu_status);
    writer.meta("imu_dev", o.imu_dev);
    writer.meta("imu_addr", std::to_string(o.imu_addr));
    writer.meta("imu_grv_interval_us", std::to_string(o.grv_us));
    writer.meta("imu_gyro_interval_us", std::to_string(o.gyro_us));
    writer.meta("imu_accel_interval_us", std::to_string(o.accel_us));
    writer.meta("imu_poll_ms", std::to_string(o.poll_ms));
    writer.meta("robot_id", o.robot_id);
    writer.meta("bus", o.bus ? "on" : "off");
    writer.meta("frame_queue", std::to_string(parts.cap.rec_frames));
    writer.meta("frontend_status", frontend_on ? "on" : "off");
    writer.meta("frontend_geometry", geometry_text(parts.core.camera));
    writer.meta("frontend_cv_threads", std::to_string(o.cv_threads));
    writer.meta("gyro_sign", std::to_string(static_cast<int>(parts.core.gyro_sign)));
    writer.meta("pan_sign", std::to_string(static_cast<int>(parts.core.pan_sign)));
    writer.flush();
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
  const bool pose_on = o.bus && o.pose;
  std::thread bus_thread;
#if defined(ROVERSLAM_HAVE_ZENOH)
  if (o.bus) {
    bus_thread = std::thread([&] {
      name_thread("rs-bus");
      ZenohBus bus;
      std::string e;
      if (!bus.open(o.robot_id, &slam.ingest(), o.connect, &e, pose_on, map_on, slam.explore() != nullptr)) {
        bus_error = e;
        bus_failed.store(true);
        return;
      }
      bus_ok.store(true);
      // The map's id is on every pose from the start, so a console that has the pose has the map's name.
      PosePublisher pose(map_on ? o.map_id : std::string());
      std::unique_ptr<MapPublisher> map_pub;
      if (map_on) {
        map_pub.reset(new MapPublisher(o.map_id, parts.map.config.max_tiles, static_cast<std::int64_t>(o.map_full_s * 1e9),
                                       parts.map.config.cell_m));
      }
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
            bus.put_control(m->kind == kOutIntent ? 3 : m->kind == kOutHome ? 4 : 1, m->data, m->len);
            q.pop();
          }
        }
        if (map_pub) {
          // The map first: a pose carries the revision of the last map message.
          map_pub->poll(*slam.map_tiles(), [&](const unsigned char* d, std::size_t n) { return bus.put_map(d, n); }, synced, now,
                        wall_ns());
          while (std::optional<zenoh::Query> q = bus.take_map_query()) {
            const std::string req = ZenohBus::query_payload(*q);
            map_pub->answer(reinterpret_cast<const unsigned char*>(req.data()), req.size(),
                            [&](const unsigned char* d, std::size_t n) { return ZenohBus::reply_map(*q, d, n); }, synced, now,
                            wall_ns());
          }
          pose.set_map_revision(map_pub->revision());
        }
        if (pose_on) {
          pose.drain([&](FrameResult* r) { return slam.pop_pose(r); },
                     [&](const unsigned char* d, std::size_t n) { return bus.put_pose(d, n); }, synced);
        }
        if (stopping) break;
        sleep_for_ns(5000000);
      }
      pose_stats = pose.stats();
      if (map_pub) {
        map_pub_stats = map_pub->stats();
        map_pub_ran = true;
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
  const auto drain_results = [&] {
    rover::slam::FrameResult r;
    while (slam.pop_result(&r)) {
      if (odom_file != nullptr) rover::slam::odom_csv_row(odom_file, r);
      last_result = r;
      have_result = true;
    }
  };

  slam.start();
  pthread_sigmask(SIG_SETMASK, &old, nullptr);
  if (!o.quiet) {
    std::fprintf(stderr, "roverslam %s: %s%s%s, imu %s, bus %s, pose %s, decode %s, front end %s\n", ROVERSLAM_VERSION,
                 recording ? "recording to " : "not recording", recording ? o.record.c_str() : "", "",
                 imu_status.c_str(), o.bus ? "on" : "off", pose_on ? "published" : "not published", decoder != nullptr ? "on" : "off",
                 frontend_on ? "on" : "off");
    if (frontend_on) std::fprintf(stderr, "roverslam: front end: %s, %d OpenCV threads\n", geometry_text(parts.core.camera).c_str(), o.cv_threads);
  }

  // Wait for the end: a signal, the time, or a recording that failed.
  const std::int64_t t_end = o.seconds > 0 ? t_start + static_cast<std::int64_t>(o.seconds * 1e9) : 0;
  std::int64_t next_status = o.status_s > 0 ? t_start + static_cast<std::int64_t>(o.status_s * 1e9) : 0;
  std::uint64_t last_frames = 0;
  bool bus_required_and_failed = false;
  while (g_signal == 0) {
    const std::int64_t now = boot_ns();
    if (t_end != 0 && now >= t_end) break;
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
    if (slam.recorder_stats().failed.load()) {
      std::fprintf(stderr, "roverslam: the recording failed: %s\n", writer.error().c_str());
      break;
    }
    drain_results();
    if (next_status != 0 && now >= next_status) {
      const Summary s = slam.summary();
      if (!o.quiet && have_result) {
        const rover::slam::OdomOut& od = last_result.odom;
        std::fprintf(stderr, "roverslam: odometry: x %.3f m, y %.3f m, heading %.1f deg (+-%.1f), speed %.3f m/s, gains %.3f/%.3f%s%s%s%s\n",
                     od.x, od.y, od.heading * 180.0 / rover::slam::kPi, std::sqrt(od.pose_cov[8]) * 180.0 / rover::slam::kPi, od.v,
                     od.gain_l, od.gain_r, (od.flags & rover::slam::kFlagStuck) ? " STUCK" : "",
                     (od.flags & rover::slam::kFlagSlip) ? " SLIP" : "", (od.flags & rover::slam::kFlagVisionLost) ? " VISION_LOST" : "",
                     (od.flags & rover::slam::kFlagLost) ? " LOST" : "");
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
  bus_stop.store(true);
  if (bus_thread.joinable()) bus_thread.join();
  drain_results();
  if (slam.explore() != nullptr) {
    const Explorer& ex = slam.explore()->explorer();
    const ExploreStats& es = ex.stats();
    std::fprintf(stderr,
                 "roverslam: explore: %s (%s); path %.1f m, %llu plans (max %.1f ms), %llu legs (%llu done), %llu stations, %llu stucks, "
                 "%llu range stops, %llu map abandons, %llu lost stops, %llu pivot stalls, %llu no progress, %llu creep ticks, %llu intents; "
                 "control messages dropped %llu\n",
                 ex.ended() ? "ended" : "did not end", ex.reason(), es.path_m, static_cast<unsigned long long>(es.plans),
                 static_cast<double>(es.plan_ns_max) / 1e6, static_cast<unsigned long long>(es.legs),
                 static_cast<unsigned long long>(es.legs_done), static_cast<unsigned long long>(es.stations),
                 static_cast<unsigned long long>(es.stucks), static_cast<unsigned long long>(es.range_stops),
                 static_cast<unsigned long long>(es.map_abandons), static_cast<unsigned long long>(es.lost_stops),
                 static_cast<unsigned long long>(es.pivot_stalls), static_cast<unsigned long long>(es.no_progress),
                 static_cast<unsigned long long>(es.creep_ticks), static_cast<unsigned long long>(es.intents),
                 static_cast<unsigned long long>(slam.explore()->out_dropped()));
  }
  if (!o.map_dump.empty() && slam.map_worker() != nullptr) {
    const Mapper& mp = slam.map_worker()->mapper();
    FileMapSink sink(o.map_dump, mp.config().cell_m);
    dump_grid(mp, &sink);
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
  if (recording) {
    // bytes_written counts what the recording holds before these closing lines; they are a few KB.
    writer.meta("stopped_boot_ns", std::to_string(t_stop));
    for (const auto& p : kv) writer.meta(p.first, p.second);
    writer.close();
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
    return 4;
  }
  return bus_required_and_failed ? 1 : 0;
}
