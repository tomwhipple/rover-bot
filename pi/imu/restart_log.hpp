// pi/imu/restart_log.hpp: every restart of the rover's BNO085 seen by imu_dump, with the hub's own reset cause, from the packets
// themselves (rover-bot#143 Next 1): the live tool feeds it what it reads and writes, `imu_dump --read FILE` the records of a --raw
// file, so both say the same. Used by the bench tool and its test only; roverslam does not include it.
//
// THE CAUSE is byte 1 of the Product ID response, asked for after every restart (ProductId::reset_cause, bno08x.hpp). The codes are the
// SH-2 Reference Manual's (6.4.5) as that header quotes them: 1 power on, 2 internal reset, 3 watchdog, 4 external, 5 other. The hub
// answers for several components; only the first, the hub's application, carries a cause, the others say 0 [device: every capture of
// 2026-12-06 and 2026-12-07], so a 0 is never taken as one.
//
// WHOSE RESTART. The reader sends a soft reset of its own when it starts over, and the hub reports cause 2 after that one too [device:
// pivot-0.6-floor.raw of 2026-12-07, the reset sent at 3.703 s]. So a "reset complete" that follows our soft reset is counted apart, and
// a 2 there says nothing about the bus or the supply. Any other cause there is the hub's own: it did not do our reset and restarted for
// another reason later [device: the same file, a watchdog restart at 10.509 s after four soft resets it ignored].
//
// WHAT IT CANNOT SEE. A restart whose "reset complete" was lost on the bus and that the reader ended with its own soft reset shows as that
// reset, and its cause is gone. A restart that came before the Product ID answer to the one before it has "cause not read".
//
// Nothing here allocates: the first kKept restarts are listed, all are counted.
#ifndef ROVER_IMU_RESTART_LOG_HPP
#define ROVER_IMU_RESTART_LOG_HPP

#include <cstddef>
#include <cstdint>
#include <cstdio>

#include "bno08x.hpp"

namespace rover {
namespace bno08x {

inline const char* reset_cause_name(std::uint8_t cause) {
  switch (cause) {
    case 1: return "power on";
    case 2: return "internal reset";
    case 3: return "watchdog";
    case 4: return "external";
    case 5: return "other";
    default: return "not a documented cause: a corrupted byte?";
  }
}

struct Restart {
  std::int64_t t_ns = 0;     // boot clock, when "reset complete" was read
  std::uint8_t cause = 0;    // 0: not read
  bool ours = false;         // the first since a soft reset of the reader's
};

class RestartLog {
 public:
  static constexpr std::size_t kKept = 64;
  static constexpr std::size_t kCauses = 7;  // 0 not read, 1 to 5 as documented, 6 any other value

  // One packet as the raw file has it: direction 0 read from the hub, 1 written to it (others are ignored).
  void packet(std::int64_t t_ns, std::uint8_t direction, const std::uint8_t* p, std::size_t len) {
    if (direction == 1) {
      if (len <= kHeaderSize) return;
      if (p[2] == kChannelExecutable && p[kHeaderSize] == 0x01) {
        settle();  // a cause still awaited is lost: the next answer is about our reset
        asked_ = soft_sent_ = true;
      } else if (p[2] == kChannelControl && p[kHeaderSize] == kReportProductIdRequest) {
        asked_ = true;
      }
      return;
    }
    if (direction != 0 || len <= kHeaderSize || (p[2] != kChannelExecutable && p[2] != kChannelControl)) return;
    // As the reader does: only a packet that is whole counts.
    if (parse_packet(p, len, [](const Event&) {}).status != ParseStatus::kOk) return;
    parse_packet(p, len, [&](const Event& e) {
      if (e.kind == EventKind::kResetComplete) {
        reset_complete(t_ns);
      } else if (e.kind == EventKind::kProductId && e.product.reset_cause != 0) {
        product_id(e.product.reset_cause);
      }
    });
  }

  std::uint8_t cause_at_start() const { return at_start_; }  // of the restart before the run, whenever that was; 0: not read
  std::uint64_t unsolicited() const { return unsolicited_; }
  std::uint64_t ours() const { return ours_; }
  // Restarts by cause, by itself or after our soft reset: 0 not read (yet), 1 to 5, 6 any other value.
  std::uint64_t by_cause(bool ours, std::size_t c) const { return by_cause_[ours ? 1 : 0][c] + (c == 0 && awaiting_ && last_.ours == ours ? 1u : 0u); }
  // As rover-bot#143 Next 1 A reads them: cause 1 points at the supply; 3, and a 2 that no soft reset of ours explains, at the bus.
  std::uint64_t supply() const { return by_cause(false, 1) + by_cause(true, 1); }
  std::uint64_t bus() const { return by_cause(false, 2) + by_cause(false, 3) + by_cause(true, 3); }
  std::size_t kept() const { return kept_; }
  const Restart& restart(std::size_t i) const { return list_[i]; }

  // The report; times are from t0_ns, with the boot clock beside them.
  void print(std::FILE* out, std::int64_t t0_ns) const {
    if (at_start_ != 0) {
      std::fprintf(out, "restarts: at the start the hub gave reset cause %u (%s): its last restart before this run\n", at_start_, reset_cause_name(at_start_));
    } else {
      std::fprintf(out, "restarts: no reset cause was read at the start\n");
    }
    print_counts(out, "by itself", false, unsolicited_);
    print_counts(out, "after our own soft reset (a 2 here is that reset, not a fault)", true, ours_);
    std::fprintf(out, "  pointing at the supply (cause 1): %llu; at the bus (cause 3, or 2 by itself): %llu\n", u(supply()), u(bus()));
    for (std::size_t i = 0; i < kept_; ++i) {
      const Restart& r = list_[i];
      std::fprintf(out, "  restart %zu at %.3f s (boot clock %.3f): ", i + 1, static_cast<double>(r.t_ns - t0_ns) / 1e9, static_cast<double>(r.t_ns) / 1e9);
      if (r.ours) std::fprintf(out, "after our soft reset, ");
      if (r.cause == 0) {
        std::fprintf(out, "cause not read\n");
      } else {
        std::fprintf(out, "cause %u (%s)\n", r.cause, reset_cause_name(r.cause));
      }
    }
    if (unsolicited_ + ours_ > kept_) std::fprintf(out, "  and %llu more, counted above but not listed\n", u(unsolicited_ + ours_ - kept_));
  }

 private:
  static unsigned long long u(std::uint64_t v) { return static_cast<unsigned long long>(v); }

  void print_counts(std::FILE* out, const char* what, bool ours, std::uint64_t total) const {
    std::fprintf(out, "  %s %llu: power on (1) %llu, internal reset (2) %llu, watchdog (3) %llu, external (4) %llu, other (5) %llu, undocumented value %llu, cause not read %llu\n",
                 what, u(total), u(by_cause(ours, 1)), u(by_cause(ours, 2)), u(by_cause(ours, 3)), u(by_cause(ours, 4)), u(by_cause(ours, 5)), u(by_cause(ours, 6)),
                 u(by_cause(ours, 0)));
  }

  void reset_complete(std::int64_t t_ns) {
    if (!asked_) return;  // queued in the hub before the run's first request: a restart from before the run
    settle();
    last_ = Restart{t_ns, 0, soft_sent_};
    soft_sent_ = false;
    awaiting_ = true;
    ++(last_.ours ? ours_ : unsolicited_);
    at_ = kept_;
    if (kept_ < kKept) list_[kept_++] = last_;
  }

  void product_id(std::uint8_t cause) {
    if (awaiting_) {
      if (at_ < kKept) list_[at_].cause = cause;
      ++by_cause_[last_.ours ? 1 : 0][cause <= 5 ? cause : 6];
      awaiting_ = false;
    } else if (at_start_ == 0 && unsolicited_ + ours_ == 0) {
      at_start_ = cause;
    }
  }

  // A restart whose cause never came.
  void settle() {
    if (awaiting_) ++by_cause_[last_.ours ? 1 : 0][0];
    awaiting_ = false;
  }

  Restart list_[kKept];
  std::size_t kept_ = 0;
  std::size_t at_ = 0;  // the awaited restart's place in the list (kKept: not listed)
  Restart last_;
  bool awaiting_ = false;
  bool asked_ = false;
  bool soft_sent_ = false;
  std::uint8_t at_start_ = 0;
  std::uint64_t unsolicited_ = 0;
  std::uint64_t ours_ = 0;
  std::uint64_t by_cause_[2][kCauses] = {};  // by itself, after our soft reset
};

// The line to hold against the pass table of rover-bot#143, Next 1. Its limits are for the wheels still.
constexpr double kPassGyroGapMs = 25.0;

struct PassRow {
  double seconds = 0;
  std::uint64_t read_errors = 0;
  std::uint64_t unsolicited = 0;
  std::uint64_t gyro_samples = 0;
  std::int64_t gyro_gap_ns = 0;  // between packets, the silence at the end of the run included
};

inline bool print_pass_row(std::FILE* out, const PassRow& r) {
  const double gap_ms = static_cast<double>(r.gyro_gap_ns) / 1e6;
  const bool ok = r.gyro_samples > 0 && r.read_errors == 0 && r.unsolicited == 0 && gap_ms <= kPassGyroGapMs;
  std::fprintf(out, "PASS TABLE imu, %.0f s: read errors %llu (limit 0), unsolicited resets %llu (limit 0), longest gyro gap ", r.seconds,
               static_cast<unsigned long long>(r.read_errors), static_cast<unsigned long long>(r.unsolicited));
  if (r.gyro_samples > 0) {
    std::fprintf(out, "%.1f ms (limit %.0f ms)", gap_ms, kPassGyroGapMs);
  } else {
    std::fprintf(out, "none: no gyro sample came");
  }
  std::fprintf(out, ": %s the limits at rest\n", ok ? "within" : "OUTSIDE");
  return ok;
}

// The same from a --raw file held in memory (imu_dump --read FILE). False when it is not such a file. A file cut short (the tool was
// killed) is reported up to the cut. The gyro's gaps are those of the plausible samples, as the reader's.
inline bool print_raw_report(std::FILE* out, const std::uint8_t* data, std::size_t n) {
  RawReader rd(data, n);
  if (!rd.ok()) return false;
  RestartLog log;
  PassRow row;
  std::int64_t t0 = 0, t_last = 0, gyro_last = 0;
  std::uint64_t records = 0;
  RawRecord rec;
  while (rd.next(&rec)) {
    if (records++ == 0) t0 = rec.t_ns;
    t_last = rec.t_ns;
    if (rec.direction == 2) ++row.read_errors;
    log.packet(rec.t_ns, rec.direction, rec.packet, rec.length);
    if (rec.direction != 0 || rec.length <= kHeaderSize || rec.packet[2] != kChannelSensor || rec.packet[kHeaderSize] != kReportTimebase) continue;
    if (parse_packet(rec.packet, rec.length, [](const Event&) {}).status != ParseStatus::kOk) continue;
    parse_packet(rec.packet, rec.length, [&](const Event& e) {
      if (e.kind != EventKind::kSample || e.report_id != kReportGyroscope || !plausible(e.sample)) return;
      if (row.gyro_samples++ > 0 && rec.t_ns - gyro_last > row.gyro_gap_ns) row.gyro_gap_ns = rec.t_ns - gyro_last;
      gyro_last = rec.t_ns;
    });
  }
  if (row.gyro_samples > 0 && t_last - gyro_last > row.gyro_gap_ns) row.gyro_gap_ns = t_last - gyro_last;
  row.unsolicited = log.unsolicited();
  row.seconds = static_cast<double>(t_last - t0) / 1e9;
  std::fprintf(out, "raw file: %llu records over %.3f s%s\n", static_cast<unsigned long long>(records), row.seconds,
               rd.ok() ? "" : "; the last record is cut short (the tool was stopped in the middle of a write)");
  log.print(out, t0);
  print_pass_row(out, row);
  return true;
}

}  // namespace bno08x
}  // namespace rover

#endif  // ROVER_IMU_RESTART_LOG_HPP
