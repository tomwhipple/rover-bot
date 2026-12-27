// pi/imu/imu_dump.cpp: reads the rover's BNO085 on its own I2C bus, /dev/i2c-3 (pi/imu/bno08x.hpp) and prints what it
// reports. Prints the product id, turns on the game rotation vector, the calibrated gyroscope and the
// accelerometer (and gravity on request), then prints samples, saves every raw packet, or prints
// the achieved rates. It never touches the drive, the pan or roverd.
//
//   imu_dump [--rate HZ] [--grv-rate HZ] [--gyro-rate HZ] [--accel-rate HZ] [--gravity-rate HZ]
//            [--seconds N] [--raw FILE] [--stats] [--quiet] [--poll-ms MS] [--reset] [--keep]
//            [--dev /dev/i2c-3] [--addr 0x4B] [--bus-khz 100]
//   imu_dump --read FILE
//
//   --rate HZ         all three reports at HZ (default 100); the others override one report; 0 turns it off
//   --seconds N       stop after N seconds of running (default: until SIGINT/SIGTERM)
//   --raw FILE        every packet read or written, with its boot-clock time (format in bno08x.hpp)
//   --stats           at the end: achieved rates, lost samples, gaps, read errors, bus time, every restart of the hub with its
//                     reset cause (restart_log.hpp), and a line to hold against the pass table of rover-bot#143
//   --read FILE       the restarts and the pass table's line from a file --raw wrote; opens no device, any machine
//   --quiet           no sample lines
//   --poll-ms MS      poll period (default 4)
//   --reset           soft-reset the sensor first (the first attempt otherwise does not)
//   --keep            leave the reports on at the end (default: turn them off)
//   --bus-khz K       the bus speed, only for the bus time computed from the bytes (default 100)
//
// One reader per device: imu_dump holds the IMU's lock (pi/slam/single_owner.hpp) for its run, and is refused while another program
// holds it (the roverslam service, another imu_dump); the time-of-flight sensor on the same bus is another device (rover-bot#240 gap 11).
//
// Exit status: 0 it ran; 1 the device cannot be opened, or another program reads it; 2 usage; 3 it never got the sensor running.
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string_view>
#include <vector>

#include "../slam/single_owner.hpp"
#include "bno08x.hpp"
#include "restart_log.hpp"

namespace {

using namespace rover::bno08x;

volatile std::sig_atomic_t g_stop = 0;

void on_signal(int) { g_stop = 1; }

// The bus with every packet logged to a file (when there is one) and shown to the restart log.
class LoggedBus {
 public:
  LoggedBus(LinuxI2c& bus, std::FILE* log) : bus_(bus), log_(log) {}

  ReadResult read_packet(std::uint8_t* buf, std::size_t cap) {
    const ReadResult r = bus_.read_packet(buf, cap);
    if (r.status == IoStatus::kOk) {
      restarts_.packet(r.time_ns, 0, buf, r.length);
      record(r.time_ns, 0, buf, r.length);
    } else if (r.status == IoStatus::kError || r.status == IoStatus::kOversize) {
      const std::uint8_t e = static_cast<std::uint8_t>(bus_.last_errno());
      record(bus_.now_ns(), r.status == IoStatus::kError ? 2 : 3, &e, 1);
    }
    return r;
  }
  bool write_packet(const std::uint8_t* pkt, std::size_t len) {
    const bool ok = bus_.write_packet(pkt, len);
    if (ok) {
      const std::int64_t t = bus_.now_ns();
      restarts_.packet(t, 1, pkt, len);
      record(t, 1, pkt, len);
    }
    return ok;
  }
  std::int64_t now_ns() { return bus_.now_ns(); }
  const RestartLog& restarts() const { return restarts_; }

 private:
  void record(std::int64_t t, std::uint8_t direction, const std::uint8_t* pkt, std::size_t len) {
    if (log_ == nullptr) return;
    std::uint8_t rec[kRawRecordHeader + kMaxPacket];
    const std::size_t n = encode_raw_record(rec, sizeof rec, t, direction, pkt, len);
    if (n != 0) std::fwrite(rec, 1, n, log_);
  }
  LinuxI2c& bus_;
  std::FILE* log_;
  RestartLog restarts_;
};

struct Options {
  std::uint32_t grv_us = 10000, gyro_us = 10000, accel_us = 10000, gravity_us = 0;
  double seconds = 0;
  const char* raw = nullptr;
  const char* read = nullptr;
  const char* dev = "/dev/i2c-3";
  int addr = 0x4B;
  double poll_ms = 4;
  double bus_khz = 100;
  bool stats = false, quiet = false, reset = false, keep = false;
};

int usage() {
  std::fputs(
      "usage: imu_dump [--rate HZ] [--grv-rate HZ] [--gyro-rate HZ] [--accel-rate HZ] [--gravity-rate HZ]\n"
      "                [--seconds N] [--raw FILE] [--stats] [--quiet] [--poll-ms MS] [--reset] [--keep]\n"
      "                [--dev PATH (default /dev/i2c-3)] [--addr 0x4B] [--bus-khz 100]\n"
      "       imu_dump --read FILE   (the restarts in a file --raw wrote)\n",
      stderr);
  return 2;
}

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

bool parse(int argc, char** argv, Options* o) {
  for (int i = 1; i < argc; ++i) {
    const std::string_view a = argv[i];
    const auto val = [&]() -> const char* { return i + 1 < argc ? argv[++i] : nullptr; };
    if (a == "--stats") {
      o->stats = true;
    } else if (a == "--quiet") {
      o->quiet = true;
    } else if (a == "--reset") {
      o->reset = true;
    } else if (a == "--keep") {
      o->keep = true;
    } else if (a == "--rate" || a == "--grv-rate" || a == "--gyro-rate" || a == "--accel-rate" ||
               a == "--gravity-rate") {
      std::uint32_t us = 0;
      const char* v = val();
      if (v == nullptr || !to_us(v, &us)) return false;
      if (a == "--rate") {
        o->grv_us = o->gyro_us = o->accel_us = us;
      } else if (a == "--grv-rate") {
        o->grv_us = us;
      } else if (a == "--gyro-rate") {
        o->gyro_us = us;
      } else if (a == "--accel-rate") {
        o->accel_us = us;
      } else {
        o->gravity_us = us;
      }
    } else if (a == "--seconds") {
      const char* v = val();
      if (v == nullptr || !to_double(v, &o->seconds)) return false;
    } else if (a == "--poll-ms") {
      const char* v = val();
      if (v == nullptr || !to_double(v, &o->poll_ms) || o->poll_ms < 0.2) return false;
    } else if (a == "--bus-khz") {
      const char* v = val();
      if (v == nullptr || !to_double(v, &o->bus_khz) || o->bus_khz < 1) return false;
    } else if (a == "--raw") {
      o->raw = val();
      if (o->raw == nullptr) return false;
    } else if (a == "--read") {
      o->read = val();
      if (o->read == nullptr) return false;
    } else if (a == "--dev") {
      o->dev = val();
      if (o->dev == nullptr) return false;
    } else if (a == "--addr") {
      const char* v = val();
      if (v == nullptr) return false;
      char* end = nullptr;
      const long n = std::strtol(v, &end, 0);
      if (end == v || *end != '\0' || n < 0x08 || n > 0x77) return false;
      if (n == 0x68) {
        std::fputs("imu_dump: 0x68 is the board's clock chip, owned by the kernel: refused\n", stderr);
        return false;
      }
      o->addr = static_cast<int>(n);
    } else {
      return false;
    }
  }
  return true;
}

void sleep_until(std::int64_t t_ns) {
  timespec ts;
  ts.tv_sec = static_cast<time_t>(t_ns / 1000000000);
  ts.tv_nsec = static_cast<long>(t_ns % 1000000000);
  while (clock_nanosleep(CLOCK_BOOTTIME, TIMER_ABSTIME, &ts, nullptr) == EINTR && g_stop == 0) {
  }
}

const char* report_name(std::uint8_t id) {
  switch (id) {
    case kReportAccelerometer: return "accel";
    case kReportGyroscope: return "gyro";
    case kReportGravity: return "gravity";
    case kReportGameRotationVector: return "game_rv";
    default: return "other";
  }
}

void print_stats(const Stats& s, const LinuxI2c& bus, std::int64_t run_ns, std::uint64_t tx0,
                 std::uint64_t bits0, std::int64_t busns0, double bus_khz, State state) {
  const double secs = static_cast<double>(run_ns) / 1e9;
  std::printf("stats: state %s, ran %.3f s\n", state_name(state), secs);
  for (std::uint8_t id = 0; id < kMaxReportId; ++id) {
    const ReportStats& r = s.report[id];
    if (r.count == 0) continue;
    const double span = static_cast<double>(r.last_ns - r.first_ns) / 1e9;
    std::printf(
        "  %-8s 0x%02x: %llu samples, %.2f Hz by the host clock (hub interval %u us = %.2f Hz), lost %llu, "
        "max gap between packets %.1f ms, between sample times %.1f ms\n",
        report_name(id), id, static_cast<unsigned long long>(r.count),
        span > 0 ? static_cast<double>(r.count - 1) / span : 0.0, r.interval_us,
        r.interval_us ? 1e6 / r.interval_us : 0.0, static_cast<unsigned long long>(r.lost),
        static_cast<double>(r.max_arrival_gap_ns) / 1e6, static_cast<double>(r.max_sample_gap_ns) / 1e6);
  }
  const double bus_s = static_cast<double>(bus.bus_ns() - busns0) / 1e9;
  const double wire_s = static_cast<double>(bus.wire_bits() - bits0) / (bus_khz * 1000.0);
  std::printf(
      "  packets %llu, empty polls %llu, read errors %llu, oversize %llu, bad packets %llu, unknown reports %llu, "
      "write failures %llu\n",
      static_cast<unsigned long long>(s.packets), static_cast<unsigned long long>(s.empty_polls),
      static_cast<unsigned long long>(s.read_errors), static_cast<unsigned long long>(s.oversize),
      static_cast<unsigned long long>(s.bad_packets), static_cast<unsigned long long>(s.unknown_reports),
      static_cast<unsigned long long>(s.write_failures));
  std::printf("  attempts %llu, restarts %llu, soft resets %llu, unsolicited resets %llu\n",
              static_cast<unsigned long long>(s.attempts), static_cast<unsigned long long>(s.restarts),
              static_cast<unsigned long long>(s.soft_resets),
              static_cast<unsigned long long>(s.unsolicited_resets));
  std::printf(
      "  re-enables %llu (Set Features sent again), bad feature responses %llu, write retries %llu, "
      "soft resets held back %llu\n",
      static_cast<unsigned long long>(s.re_enables), static_cast<unsigned long long>(s.bad_feature_responses),
      static_cast<unsigned long long>(s.write_retries), static_cast<unsigned long long>(s.deferred_resets));
  std::printf(
      "  bus: %llu transactions, syscall time %.3f s = %.1f%% of the run, wire time at %.0f kHz from the "
      "bytes %.3f s = %.1f%%\n",
      static_cast<unsigned long long>(bus.transactions() - tx0), bus_s, secs > 0 ? 100.0 * bus_s / secs : 0.0,
      bus_khz, wire_s, secs > 0 ? 100.0 * wire_s / secs : 0.0);
}

// --read FILE: the exit status.
int read_file(const char* path) {
  std::FILE* f = std::fopen(path, "rb");
  if (f == nullptr) {
    std::fprintf(stderr, "imu_dump: cannot read %s: %s\n", path, std::strerror(errno));
    return 1;
  }
  std::vector<std::uint8_t> bytes;
  std::uint8_t buf[65536];
  std::size_t n = 0;
  while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) bytes.insert(bytes.end(), buf, buf + n);
  const bool bad = std::ferror(f) != 0;
  std::fclose(f);
  if (bad || !print_raw_report(stdout, bytes.data(), bytes.size())) {
    std::fprintf(stderr, "imu_dump: %s: %s\n", path, bad ? "read error" : "not a file imu_dump --raw wrote");
    return 1;
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  Options o;
  if (!parse(argc, argv, &o)) return usage();
  if (o.read != nullptr) return read_file(o.read);

  rover::slam::DeviceLock lock;  // held to the end: one reader of the IMU
  std::string lock_err;
  if (!lock.acquire(o.dev, o.addr, &lock_err)) {
    std::fprintf(stderr, "imu_dump: %s\n", lock_err.c_str());
    return 1;
  }
  LinuxI2c bus;
  if (!bus.open(o.dev, o.addr)) {
    std::fprintf(stderr, "imu_dump: cannot open %s at 0x%02X: %s\n", o.dev, o.addr, std::strerror(errno));
    return 1;
  }
  std::FILE* raw = nullptr;
  if (o.raw != nullptr) {
    raw = std::fopen(o.raw, "wb");
    if (raw == nullptr) {
      std::fprintf(stderr, "imu_dump: cannot write %s: %s\n", o.raw, std::strerror(errno));
      return 1;
    }
    std::fwrite(kRawMagic, 1, sizeof kRawMagic, raw);
  }
  struct sigaction sa;
  std::memset(&sa, 0, sizeof sa);
  sa.sa_handler = on_signal;
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);

  Config cfg;
  cfg.game_rotation_us = o.grv_us;
  cfg.gyro_us = o.gyro_us;
  cfg.accel_us = o.accel_us;
  cfg.gravity_us = o.gravity_us;
  cfg.poll_ns = static_cast<std::int64_t>(o.poll_ms * 1e6);
  cfg.reset_first = o.reset;

  LoggedBus logged(bus, raw);
  Bno08x<LoggedBus> drv(logged, cfg);
  bool printed_id = false;
  bool was_running = false;
  std::int64_t run0 = 0;
  std::uint64_t tx0 = 0, bits0 = 0;
  std::int64_t busns0 = 0;
  const std::int64_t t_begin = boot_ns();
  // A sensor that never comes up still ends: ten seconds of attempts when no run time is asked for.
  const std::int64_t give_up = t_begin + static_cast<std::int64_t>((o.seconds > 0 ? o.seconds : 0) * 1e9) + 30000000000LL;

  const auto on_event = [&](const Event& e, std::int64_t packet_ns) {
    if (e.kind == EventKind::kProductId && !printed_id) {
      printed_id = true;
      std::printf("product id: reset cause %u, firmware %u.%u.%u, part number %u, build %u\n", e.product.reset_cause,
                  e.product.sw_major, e.product.sw_minor, e.product.sw_patch, e.product.part_number,
                  e.product.build_number);
    } else if (e.kind == EventKind::kFeatureResponse) {
      std::printf("feature 0x%02x: interval %u us (%.2f Hz)\n", e.feature.report_id, e.feature.interval_us,
                  e.feature.interval_us ? 1e6 / e.feature.interval_us : 0.0);
    } else if (e.kind == EventKind::kSample && !o.quiet) {
      const Sample& s = e.sample;
      const std::int64_t t = sample_time_ns(packet_ns, s);
      std::printf("%.6f %-7s seq %3u acc %u", static_cast<double>(t) / 1e9, report_name(s.report_id), s.sequence,
                  s.accuracy);
      for (unsigned k = 0; k < s.count; ++k) std::printf(" %+.5f", s.v[k]);
      std::printf("\n");
    }
  };

  while (g_stop == 0) {
    const std::int64_t next = drv.step(on_event);
    const std::int64_t now = boot_ns();
    if (drv.state() == State::kRunning && !was_running) {
      was_running = true;
      run0 = now;
      tx0 = bus.transactions();
      bits0 = bus.wire_bits();
      busns0 = bus.bus_ns();
    }
    if (was_running && o.seconds > 0 && now - run0 >= static_cast<std::int64_t>(o.seconds * 1e9)) break;
    if (!was_running && now > give_up) break;
    if (std::fflush(stdout) != 0 && errno == EPIPE) break;
    sleep_until(next);
  }
  const std::int64_t t_end = boot_ns();
  const std::int64_t run_ns = was_running ? t_end - run0 : 0;
  if (o.stats) {
    const Stats& s = drv.stats();
    print_stats(s, bus, run_ns, tx0, bits0, busns0, o.bus_khz, drv.state());
    logged.restarts().print(stdout, t_begin);
    const ReportStats& gyro = s.report[kReportGyroscope];
    PassRow row;
    row.seconds = static_cast<double>(run_ns) / 1e9;
    row.read_errors = s.read_errors;
    row.unsolicited = s.unsolicited_resets;
    row.gyro_samples = gyro.count;
    row.gyro_gap_ns = gyro.max_arrival_gap_ns;
    if (gyro.count > 0 && t_end - gyro.last_ns > row.gyro_gap_ns) row.gyro_gap_ns = t_end - gyro.last_ns;
    print_pass_row(stdout, row);
  }
  // The counters above are before the shutdown packets: the shutdown is not part of the run.
  bool quiet_ok = true;
  if (!o.keep) quiet_ok = drv.shutdown();
  if (raw != nullptr) std::fclose(raw);
  if (!quiet_ok) std::fputs("imu_dump: could not turn every report off\n", stderr);
  std::fflush(stdout);
  return was_running ? 0 : 3;
}
