// pi/tof/tof_dump.cpp: reads the rover's VL53L8CX time-of-flight sensor on its I2C bus (pi/tof/vl53l8cx.hpp) and
// prints what it reports: a picture of the 8x8 grid in centimetres, the frame rate and the bus statistics.
// It never touches the drive, the pan or roverd. It starts the sensor itself (the 84 KB firmware goes over the
// bus first: seconds on the software bus, with the progress on stderr) and stops it at the end.
//
//   tof_dump [--dev /dev/i2c-3] [--addr 0x29] [--seconds N] [--stats] [--raw FILE] [--quiet] [--every N]
//            [--hz N] [--side 8|4] [--autonomous [--integration-ms MS]] [--target-order closest|strongest]
//            [--sharpener PERCENT] [--chunk BYTES] [--yield-ms MS] [--poll-ms MS] [--flip-rows] [--flip-cols] [--bus-khz K]
//            [--give-up SECONDS]
//
//   --dev, --addr   the bus and the sensor's 7-bit address (default /dev/i2c-3 and 0x29: the IMU's software bus; /dev/i2c-tof: its own, over USB;
//                   docs/2026-12-09-tof-pi-side.md)
//   --seconds N     stop after N seconds of ranging (default: until SIGINT or SIGTERM)
//   --hz N          ranging frequency (default 10; at most 15 at 8x8, 60 at 4x4)
//   --every N       print the picture of every Nth frame (default 5)
//   --quiet         no pictures
//   --stats         at the end: frames, rate, frames missed by the clock, the stream count's steps (vl53l8cx.hpp, FRAMES LOST), a
//                   line to hold against the pass table of rover-bot#143, errors, restarts, the bus's counts and the share of the run
//                   spent inside the kernel on the bus
//   --raw FILE      every frame, as the 400 bytes of rover::slam::TofFrame after a 16-byte header
//                   ("ROVERTOF", u32 version 1, u32 record size)
//   --chunk BYTES   the longest transaction (default 128): a long transfer is cut so that another device on the
//                   bus (the IMU) can get in between
//   --yield-ms MS   a pause after each transaction (default 0, none), so a waiting IMU poll goes next: 1 is what
//                   roverslam does (kTofYieldMs); without it a frame's four chunks can go out back to back (SharedBus, tof_source.hpp)
//   --bus-khz K     only for the bus share computed from the wire bits (default 150, the software bus: see the document)
//   --give-up S     exit 3 if ranging has not started after S seconds (default 120)
//
// The picture: row 0 on top, as seen from behind the sensor; a number is a range in cm that the sensor vouches
// for (status 5 or 9); "NNN?" is a range it does not vouch for; "  -" is no target.
//
// One reader per device: tof_dump holds the sensor's lock (pi/slam/single_owner.hpp) for its run, and is refused while another program
// holds it (roverslam with slam_tof_read = on, another tof_dump). The IMU on the same bus is another device: roverslam reading it does not
// stop tof_dump (rover-bot#240 gap 11).
//
// Exit status: 0 it ran; 1 the device is not there or cannot be opened, or another program reads it; 2 usage; 3 ranging never started.
#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <string_view>

#include "tof_node.hpp"
#include "tof_report.hpp"
#include "tof_source.hpp"
#include "vl53l8cx.hpp"

namespace {

using namespace rover::tof;

volatile std::sig_atomic_t g_stop = 0;

void on_signal(int) { g_stop = 1; }

struct Options {
  const char* dev = "/dev/i2c-3";
  int addr = 0x29;
  double seconds = 0;
  double give_up = 120;
  const char* raw = nullptr;
  bool stats = false, quiet = false;
  int every = 5;
  double bus_khz = 150;
  std::size_t chunk = 128;
  int yield_ms = 0;
  double poll_ms = 2;
  Config cfg;
};

int usage() {
  std::fputs(
      "usage: tof_dump [--dev /dev/i2c-3] [--addr 0x29] [--seconds N] [--stats] [--raw FILE] [--quiet] [--every N]\n"
      "                [--hz N] [--side 8|4] [--autonomous [--integration-ms MS]] [--target-order closest|strongest]\n"
      "                [--sharpener PERCENT] [--chunk BYTES] [--yield-ms MS] [--poll-ms MS] [--flip-rows]\n"
      "                [--flip-cols] [--bus-khz K] [--give-up SECONDS]\n",
      stderr);
  return 2;
}

bool to_double(const char* s, double* out) {
  char* end = nullptr;
  *out = std::strtod(s, &end);
  return end != s && *end == '\0' && *out >= 0 && *out < 1e9;
}

bool to_int(const char* s, int* out) {
  char* end = nullptr;
  const long v = std::strtol(s, &end, 0);
  if (end == s || *end != '\0' || v < 0 || v > 1000000) return false;
  *out = static_cast<int>(v);
  return true;
}

// One option that takes a value; false for an unknown option or a value out of range.
bool parse_value(std::string_view a, const char* v, Options* o) {
  int n = 0;
  double d = 0;
  if (a == "--dev") {
    o->dev = v;
  } else if (a == "--raw") {
    o->raw = v;
  } else if (a == "--target-order") {
    const std::string_view t = v;
    if (t != "closest" && t != "strongest") return false;
    o->cfg.target_order = t == "closest" ? 1 : 2;
  } else if (a == "--addr") {
    if (!to_int(v, &n) || n <= 0 || n >= 0x78) return false;
    o->addr = n;
  } else if (a == "--seconds") {
    if (!to_double(v, &d)) return false;
    o->seconds = d;
  } else if (a == "--give-up") {
    if (!to_double(v, &d) || d <= 0) return false;
    o->give_up = d;
  } else if (a == "--hz") {
    if (!to_int(v, &n) || n < 1 || n > 60) return false;
    o->cfg.hz = n;
  } else if (a == "--side") {
    if (!to_int(v, &n) || (n != 4 && n != 8)) return false;
    o->cfg.side = n;
  } else if (a == "--every") {
    if (!to_int(v, &n) || n < 1) return false;
    o->every = n;
  } else if (a == "--integration-ms") {
    if (!to_int(v, &n) || n < 2 || n > 1000) return false;
    o->cfg.integration_ms = n;
  } else if (a == "--sharpener") {
    if (!to_int(v, &n) || n > 99) return false;
    o->cfg.sharpener_percent = n;
  } else if (a == "--chunk") {
    if (!to_int(v, &n) || n < 32 || n > 4000) return false;
    o->chunk = static_cast<std::size_t>(n);
  } else if (a == "--yield-ms") {
    if (!to_int(v, &n) || n > 100) return false;
    o->yield_ms = n;
  } else if (a == "--poll-ms") {
    if (!to_double(v, &d) || d < 0.1 || d > 1000) return false;
    o->poll_ms = d;
  } else if (a == "--bus-khz") {
    if (!to_double(v, &d) || d <= 0) return false;
    o->bus_khz = d;
  } else {
    return false;
  }
  return true;
}

bool parse(int argc, char** argv, Options* o) {
  for (int i = 1; i < argc; ++i) {
    const std::string_view a = argv[i];
    if (a == "--stats") {
      o->stats = true;
    } else if (a == "--quiet") {
      o->quiet = true;
    } else if (a == "--autonomous") {
      o->cfg.continuous = false;
    } else if (a == "--flip-rows") {
      o->cfg.flip_rows = true;
    } else if (a == "--flip-cols") {
      o->cfg.flip_cols = true;
    } else {
      if (i + 1 >= argc) return false;   // every other option takes a value
      if (!parse_value(a, argv[++i], o)) return false;
    }
  }
  if (o->cfg.side == 8 && o->cfg.hz > 15) return false;   // ST: 8x8 up to 15 Hz
  return true;
}

void print_frame(const Frame& f, std::int64_t t0) {
  const int side = f.side;
  std::printf("frame at %.3f s (cm; row 0 on top, column 0 on the left, seen from behind the sensor)\n",
              static_cast<double>(static_cast<std::int64_t>(f.boot_ns) - t0) / 1e9);
  for (int r = 0; r < side; ++r) {
    for (int c = 0; c < side; ++c) {
      const std::size_t i = static_cast<std::size_t>(r) * static_cast<std::size_t>(side) + static_cast<std::size_t>(c);
      if (f.range_mm[i] == 0) {
        std::printf("   - ");
      } else if (f.valid[i] != 0) {
        std::printf("%4d ", (f.range_mm[i] + 5) / 10);
      } else {
        std::printf("%3d? ", (f.range_mm[i] + 5) / 10);
      }
    }
    std::printf("\n");
  }
}

void progress(void*, std::size_t sent, std::size_t total) {
  static int shown = -1;
  const int pct = static_cast<int>(100 * sent / total) / 10 * 10;
  if (pct != shown) {
    shown = pct;
    std::fprintf(stderr, "tof_dump: firmware %d%% (%zu of %zu bytes)\n", pct, sent, total);
  }
}

void sleep_until(std::int64_t t_ns) {
  timespec ts;
  ts.tv_sec = t_ns / 1000000000;
  ts.tv_nsec = t_ns % 1000000000;
  while (clock_nanosleep(CLOCK_BOOTTIME, TIMER_ABSTIME, &ts, nullptr) == EINTR && g_stop == 0) {
  }
}

}  // namespace

int main(int argc, char** argv) {
  Options o;
  if (!parse(argc, argv, &o)) return usage();
  o.cfg.poll_ns = static_cast<std::int64_t>(o.poll_ms * 1e6);

  NodeTransport bus(o.dev, o.addr, o.chunk);  // the node and the sensor's lock, held to the end: one reader of the sensor
  std::string why;
  if (!bus.ready(&why)) {
    std::fprintf(stderr, "tof_dump: %s\n", why.c_str());
    return 1;
  }
  std::FILE* raw = nullptr;
  if (o.raw != nullptr) {
    raw = std::fopen(o.raw, "wbx");
    if (raw == nullptr) {
      std::fprintf(stderr, "tof_dump: cannot create %s: %s\n", o.raw, std::strerror(errno));
      return 1;
    }
    const std::uint32_t head[2] = {1, static_cast<std::uint32_t>(sizeof(Frame))};
    std::fwrite("ROVERTOF", 1, 8, raw);
    std::fwrite(head, sizeof head[0], 2, raw);
  }
  struct sigaction sa;
  std::memset(&sa, 0, sizeof sa);
  sa.sa_handler = on_signal;
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);

  SharedBus shared(bus, o.chunk, static_cast<std::uint32_t>(o.yield_ms));
  Vl53l8cx reader(shared, o.cfg);
  reader.set_progress(progress, nullptr);
  const std::int64_t t_begin = boot_ns();
  std::int64_t t_first = 0;
  std::uint64_t seen = 0;
  while (g_stop == 0) {
    const std::int64_t next = reader.step([&](const Frame& f) {
      if (t_first == 0) t_first = static_cast<std::int64_t>(f.boot_ns);
      if (raw != nullptr) std::fwrite(&f, sizeof f, 1, raw);
      if (!o.quiet && seen % static_cast<std::uint64_t>(o.every) == 0) print_frame(f, t_first);
      ++seen;
    });
    const std::int64_t now = boot_ns();
    if (t_first == 0 && static_cast<double>(now - t_begin) / 1e9 > o.give_up) break;
    if (t_first != 0 && o.seconds > 0 && static_cast<double>(now - t_first) / 1e9 >= o.seconds) break;
    if (next > now) sleep_until(next);
  }
  const std::int64_t t_end = boot_ns();
  const bool stopped_ok = reader.shutdown();
  if (raw != nullptr) std::fclose(raw);

  const Stats& s = reader.stats();
  if (o.stats || t_first == 0) {
    const double run_s = t_first != 0 ? static_cast<double>(t_end - t_first) / 1e9 : 0;
    const BusCounters& c = bus.bus_counters();
    std::printf("state: %s; attempts %llu, failed starts %llu, restarts %llu (for bad frames %llu); last start took %.2f s; firmware %llu bytes sent in the last start\n",
                state_name(reader.state()), static_cast<unsigned long long>(s.attempts), static_cast<unsigned long long>(s.failed_attempts),
                static_cast<unsigned long long>(s.restarts), static_cast<unsigned long long>(s.bad_frame_restarts), static_cast<double>(s.last_start_ns) / 1e9,
                static_cast<unsigned long long>(s.firmware_bytes));
    print_frames(stdout, s, run_s, o.cfg.hz);
    std::printf("errors: bus %llu, timeouts %llu, driver %llu (last status %u), wrong device %llu, frame size %llu; last errno %d (%s)\n",
                static_cast<unsigned long long>(s.bus_errors), static_cast<unsigned long long>(s.timeouts),
                static_cast<unsigned long long>(s.driver_errors), static_cast<unsigned>(s.last_status),
                static_cast<unsigned long long>(s.wrong_device), static_cast<unsigned long long>(s.bad_size), s.last_errno,
                s.last_errno != 0 ? std::strerror(s.last_errno) : "none");
    std::printf("polls: %llu, of which empty %llu; silicon %d C\n", static_cast<unsigned long long>(s.polls),
                static_cast<unsigned long long>(s.empty_polls), static_cast<int>(s.silicon_temp_degc));
    const double total_s = static_cast<double>(t_end - t_begin) / 1e9;
    std::printf("bus: %llu transactions (%llu failed), %llu data bytes, %llu wire bits in %.1f s; syscall time %.1f %% of the run\n",
                static_cast<unsigned long long>(c.transactions), static_cast<unsigned long long>(c.failed),
                static_cast<unsigned long long>(c.bytes), static_cast<unsigned long long>(c.wire_bits), total_s,
                total_s > 0 ? 100.0 * static_cast<double>(c.bus_ns) / 1e9 / total_s : 0.0);
    if (bus.times_gone() != 0) {
      std::printf("bus: %s WENT AWAY %llu time(s) during the run (a USB adapter that dropped off: its cable, its supply)\n", o.dev,
                  static_cast<unsigned long long>(bus.times_gone()));
    }
    if (total_s > 0) {
      std::printf("bus: %.1f kbit/s on the wire = %.0f %% of a %.0f kHz bus (on bus 3 the IMU's reader takes about 74 kbit/s beside it; see the document)\n",
                  static_cast<double>(c.wire_bits) / total_s / 1000.0,
                  100.0 * static_cast<double>(c.wire_bits) / total_s / (o.bus_khz * 1000.0), o.bus_khz);
    }
    print_pass_row(stdout, s, run_s, o.cfg.hz);
    if (!stopped_ok && t_first != 0) std::printf("note: the sensor did not accept the stop command\n");
  }
  if (t_first == 0) {
    std::fprintf(stderr, "tof_dump: the sensor never started ranging (see the counts above; the document says what each means)\n");
    return 3;
  }
  return 0;
}
