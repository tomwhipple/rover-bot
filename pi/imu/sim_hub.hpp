// pi/imu/sim_hub.hpp: a simulated BNO085 on a simulated bus, for the recovery tests of the reader
// (test_bno08x.cpp). It is a Bus for Bno08x<Bus> and answers the way the real hub did in the captures
// of 2026-12-06 and 2026-12-07 (/home/claw/rover-data/imu/): every number below is from them.
//   * A restart (its own, or after our soft reset) is NACKs on every read and write for a while
//     (92 ms: the captures' runs of failed reads were 90 to 160 ms; our soft reset to its advertisement
//     was 147 ms), then the advertisement and "reset complete", then 65 ms later the command response
//     "initialize complete" (0xF1), and every report off.
//   * It answers a Product ID request at once with the two real answers' first; its reset cause is the last restart's (2 unless scripted).
//   * A Set Feature is answered by a Get Feature response 40 ms later (37 and 42 ms seen), and the
//     report then streams at its interval, one packet per read when several are due.
//   * A write to a hub that NACKs is retried by the transport for 20 ms, as LinuxI2c::write_packet does,
//     and then fails.
// What the tests can script (each knob is one failure seen, or suspected, on the real bus):
//   reboots at given times; NACK windows for reads and writes; the next N Set Features swallowed (no
//   answer, nothing enabled), answered with a bogus interval and not enabled, or obeyed but answered
//   with a bogus interval; Set Features before "initialize complete" swallowed; a hub that is deaf
//   (answers reads with "nothing" and ignores every command, the soft reset too) between two times and
//   restarts itself by its watchdog at the end; a hub that goes deaf after a soft reset of the host's.
// Nothing here allocates after construction. Test code, and the twin's hanging IMU bus (roverslam --sim-imu-hang, pi/slam/sim_imu_bus.hpp).
#ifndef ROVER_IMU_SIM_HUB_HPP
#define ROVER_IMU_SIM_HUB_HPP

#include <cstdint>
#include <cstring>

#include "bno08x.hpp"

namespace rover {
namespace bno08x {
namespace sim {

constexpr std::int64_t kMs = 1000000;
constexpr std::int64_t kSec = 1000000000;

class SimHub {
 public:
  std::int64_t now = 0;

  // ---- the script ----
  std::int64_t boot_nak_ns = 92 * kMs;     // an own restart: NACKs for this long
  std::int64_t soft_reset_ns = 147 * kMs;  // a soft reset: NACKs for this long
  std::int64_t init_ns = 65 * kMs;         // from the advertisement to "initialize complete"
  std::int64_t response_ns = 40 * kMs;     // Set Feature to its Get Feature response
  std::int64_t reboot_at[32] = {};         // the hub restarts by itself at these times (ascending)
  std::uint8_t reboot_cause[32] = {};      // ... with this reset cause in the Product ID answer; 0: 2, internal
  int n_reboot_at = 0;
  std::int64_t write_nak_from[8] = {}, write_nak_to[8] = {};  // writes NACK in these windows (reads do not)
  int n_write_nak = 0;
  int drop_sets = 0;                       // the next N Set Features are lost on the wire
  int bogus_sets = 0;                      // the next N are lost and answered with a corrupt interval
  int bogus_responses = 0;                 // the next N are obeyed, their response carries a corrupt interval
  bool swallow_before_init = false;        // commands before "initialize complete" are lost (not Product ID)
  std::int64_t deaf_from = -1, deaf_to = -1;  // between: nothing pending, every command ignored; at deaf_to the watchdog restarts the hub
  bool deaf_heals_quietly = false;         // ... or, with this, it just starts listening again, nothing enabled
  std::int64_t deaf_after_host_reset_to = -1;  // a soft reset of the host's leaves the hub deaf until then (then a watchdog restart)
  std::int64_t silent_from = -1, silent_to = -1;  // alive and answering, sends no reports (enabled ones stay enabled)

  // ---- what it saw ----
  int soft_resets = 0;                     // soft resets that reached the hub's firmware (not ignored)
  int soft_resets_sent = 0;                // soft reset writes that the bus accepted
  int set_feature_writes = 0;              // Set Features the bus accepted
  int pid_requests = 0;
  int boots = 0;
  std::int64_t last_boot_ns = 0;

  std::int64_t now_ns() { return now; }

  ReadResult read_packet(std::uint8_t* buf, std::size_t cap) {
    now += 300000;
    advance();
    ReadResult r;
    r.time_ns = now;
    if (nak(now)) {
      r.status = IoStatus::kError;
      return r;
    }
    if (in_deaf() || head_ == tail_) {
      r.status = IoStatus::kNone;
      return r;
    }
    const Slot& s = q_[head_ % kQueue];
    if (s.len > cap) {
      r.status = IoStatus::kOversize;
      return r;
    }
    std::memcpy(buf, s.b, s.len);
    r.status = IoStatus::kOk;
    r.length = s.len;
    ++head_;
    now += static_cast<std::int64_t>(s.len) * 90000;
    return r;
  }

  bool write_packet(const std::uint8_t* pkt, std::size_t len) {
    advance();
    bool ok = false;
    for (int attempt = 0; attempt < 20 && !ok; ++attempt) {
      if (!nak(now) && !write_nak(now)) {
        ok = true;
        break;
      }
      now += kMs;
      advance();
    }
    if (!ok) return false;
    now += 500000;
    Header h;
    parse_header(pkt, len, &h);
    const std::uint8_t first = len > 4 ? pkt[4] : 0;
    if (h.channel == kChannelExecutable && first == 0x01) {
      ++soft_resets_sent;
      if (in_deaf()) return true;
      ++soft_resets;
      if (deaf_after_host_reset_to >= 0) {
        boot(now, soft_reset_ns);
        deaf_from = now + soft_reset_ns + 30 * kMs;  // it answers the first Product ID, then goes deaf (2026-12-07, 3.87 s)
        deaf_to = deaf_after_host_reset_to;
        deaf_after_host_reset_to = -1;
      } else {
        boot(now, soft_reset_ns);
      }
      return true;
    }
    if (in_deaf()) return true;
    if (h.channel == kChannelControl && first == kReportProductIdRequest) {
      ++pid_requests;
      const std::uint8_t a[20] = {0x14, 0x80, 0x02, 0x03, 0xf8, cause_, 0x03, 0x02, 0xb4, 0xa6,
                                  0x98, 0x00, 0x06, 0x00, 0x00, 0x00, 0x0d, 0x00, 0x00, 0x00};
      push(a, sizeof a);
      return true;
    }
    if (h.channel == kChannelControl && first == kReportSetFeature && len >= 13) {
      ++set_feature_writes;
      const std::uint8_t id = pkt[5];
      const std::uint32_t interval = get_u32(pkt + 9);
      if (swallow_before_init && !init_sent_) return true;
      if (drop_sets > 0) {
        --drop_sets;
        return true;
      }
      if (bogus_sets > 0) {
        --bogus_sets;
        respond(id, 4294922000u);
        return true;
      }
      enabled_[id] = interval != 0;
      interval_[id] = interval;
      if (interval != 0) next_report_[id] = now + response_ns + interval * 1000LL;
      std::uint32_t shown = interval;
      if (bogus_responses > 0) {
        --bogus_responses;
        shown = 4294922000u;
      }
      respond(id, shown);
      return true;
    }
    return true;
  }

  // The hub restarts: NACKs for nak_ns, then the start-up packets, every report off.
  void boot(std::int64_t at, std::int64_t nak_ns, std::uint8_t cause = 2) {
    ++boots;
    cause_ = cause != 0 ? cause : 2;
    last_boot_ns = at;
    head_ = tail_ = 0;
    n_pending_ = 0;
    for (bool& e : enabled_) e = false;
    nak_until_ = at + nak_ns;
    adv_at_ = nak_until_;
    f1_at_ = nak_until_ + init_ns;
    adv_sent_ = init_sent_ = false;
  }

  // The report's sequence number, the first one after a restart continues (the hub's counters live on).
  std::uint8_t seq_[kMaxReportId] = {};

 private:
  static constexpr std::size_t kQueue = 64;
  static constexpr std::size_t kMax = 320;
  struct Slot {
    std::uint8_t b[kMax];
    std::size_t len;
  };
  struct Pending {
    std::int64_t at;
    std::uint8_t id;
    std::uint32_t interval;
  };

  bool nak(std::int64_t t) const { return t < nak_until_; }
  bool write_nak(std::int64_t t) const {
    for (int k = 0; k < n_write_nak; ++k) {
      if (t >= write_nak_from[k] && t < write_nak_to[k]) return true;
    }
    return false;
  }
  bool in_deaf() const { return deaf_from >= 0 && now >= deaf_from && now < deaf_to; }

  void respond(std::uint8_t id, std::uint32_t shown) {
    if (n_pending_ < 8) pending_[n_pending_++] = Pending{now + response_ns, id, shown};
  }

  void push(const std::uint8_t* p, std::size_t len) {
    if (head_ + kQueue == tail_) ++head_;
    Slot& s = q_[tail_ % kQueue];
    s.len = len;
    std::memcpy(s.b, p, len);
    ++tail_;
  }

  // Applies what is due by now: scheduled restarts, the deaf hub's watchdog, start-up packets,
  // delayed responses and the reports.
  void advance() {
    while (next_reboot_ < n_reboot_at && reboot_at[next_reboot_] <= now) {
      boot(reboot_at[next_reboot_], boot_nak_ns, reboot_cause[next_reboot_]);
      ++next_reboot_;
    }
    if (deaf_from >= 0 && !deaf_done_ && now >= deaf_to) {
      deaf_done_ = true;
      if (!deaf_heals_quietly) {
        boot(deaf_to, boot_nak_ns, 3);
      } else {
        for (bool& e : enabled_) e = false;  // it was never told to send anything
      }
    }
    if (!adv_sent_ && nak_until_ > 0 && now >= adv_at_ && boots > 0) {
      adv_sent_ = true;
      static const std::uint8_t adv[24] = {0x18, 0x81, 0x00, 0x01, 0x00, 0x01, 0x04, 0x00, 0x00, 0x00, 0x00, 0x80,
                                           0x06, 0x31, 0x2e, 0x30, 0x2e, 0x30, 0x00, 0x02, 0x02, 0x00, 0x01, 0x03};
      push(adv, sizeof adv);
    }
    if (!init_sent_ && boots > 0 && now >= f1_at_ && adv_sent_) {
      // "initialize complete" first, then "reset complete" (2026-12-07: 3.598 and 3.599, 10.509 and 10.509).
      init_sent_ = true;
      static const std::uint8_t f1[20] = {0x14, 0x80, 0x02, 0x01, 0xf1, 0x00, 0x84, 0x00, 0x00, 0x00,
                                          0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
      static const std::uint8_t rc[5] = {0x05, 0x80, 0x01, 0x01, 0x01};
      push(f1, sizeof f1);
      push(rc, sizeof rc);
    }
    std::size_t k = 0;
    while (k < n_pending_) {
      if (pending_[k].at <= now && !nak(now)) {
        std::uint8_t p[21] = {0x15, 0x80, 0x02, 0x07, kReportGetFeatureResponse, pending_[k].id, 0, 0, 0};
        put_u32(p + 9, pending_[k].interval);
        push(p, sizeof p);
        pending_[k] = pending_[--n_pending_];
      } else {
        ++k;
      }
    }
    if (nak(now) || in_deaf() || (silent_from >= 0 && now >= silent_from && now < silent_to)) {
      // The hub's FIFO is small: what it did not send is lost, not queued for later.
      for (std::uint8_t id = 0; id < kMaxReportId; ++id) {
        if (enabled_[id] && next_report_[id] <= now) next_report_[id] = now + static_cast<std::int64_t>(interval_[id]) * 1000LL;
      }
      return;
    }
    SimPkt p(kChannelSensor, 0);
    p.timebase(30);
    bool any = false;
    for (std::uint8_t id = 0; id < kMaxReportId; ++id) {
      if (!enabled_[id]) continue;
      const std::int64_t period = interval_[id] * 1000LL;
      while (next_report_[id] <= now) {
        const std::uint8_t seq = seq_[id]++;
        if (id == kReportGameRotationVector) p.report(id, seq, 3, 0, {0, 0, 0, 16384});
        else if (id == kReportGyroscope) p.report(id, seq, 3, 0, {0, 0, 0});
        else p.report(id, seq, 3, 0, {0, 0, 2511});
        next_report_[id] += period;
        any = true;
        if (p.size() > 200) break;
      }
    }
    if (any) push(p.data(true), p.size());
  }

  class SimPkt {
   public:
    SimPkt(std::uint8_t channel, std::uint8_t seq) {
      b_[2] = channel;
      b_[3] = seq;
      n_ = kHeaderSize;
    }
    SimPkt& timebase(std::uint32_t ticks) {
      b_[n_++] = kReportTimebase;
      put_u32(b_ + n_, ticks);
      n_ += 4;
      return *this;
    }
    SimPkt& report(std::uint8_t id, std::uint8_t seq, std::uint8_t status, std::uint8_t delay,
                   std::initializer_list<std::int16_t> values) {
      b_[n_++] = id;
      b_[n_++] = seq;
      b_[n_++] = status;
      b_[n_++] = delay;
      for (const std::int16_t v : values) {
        put_u16(b_ + n_, static_cast<std::uint16_t>(v));
        n_ += 2;
      }
      return *this;
    }
    const std::uint8_t* data(bool continuation) {
      b_[0] = static_cast<std::uint8_t>(n_ & 0xFFu);
      b_[1] = static_cast<std::uint8_t>(((n_ >> 8) & 0x7Fu) | (continuation ? 0x80u : 0u));
      return b_;
    }
    std::size_t size() const { return n_; }

   private:
    std::uint8_t b_[kMax] = {};
    std::size_t n_ = 0;
  };

  Slot q_[kQueue];
  std::size_t head_ = 0, tail_ = 0;
  Pending pending_[8];
  std::size_t n_pending_ = 0;
  bool enabled_[kMaxReportId] = {};
  std::uint32_t interval_[kMaxReportId] = {};
  std::int64_t next_report_[kMaxReportId] = {};
  std::int64_t nak_until_ = 0;
  std::int64_t adv_at_ = 0, f1_at_ = 0;
  bool adv_sent_ = true, init_sent_ = true;  // a hub that never restarted has long since sent them
  bool deaf_done_ = false;
  int next_reboot_ = 0;
  std::uint8_t cause_ = 2;
};

// What the hub did in pivot-0.6-floor.raw (2026-12-07, times in seconds from the capture's start), as a script:
//   * 3.436: the hub restarts by itself (NACKs to 3.528, advertisement 3.533, initialize complete 3.598).
//   * 3.604 to 3.640: a write to it fails (the one write failure of the run: the first Set Feature after
//     the Product ID answer; the reader then soft-reset the hub at 3.703).
//   * a hub that the host soft-reset (3.703) boots, answers the first Product ID (3.867) and is then deaf:
//     no answer to three Set Features, to three more soft resets (4.57, 6.97, 9.77), nothing but "nothing
//     pending" and four stray failed reads, until it restarts by itself at 10.28 (reset cause 3, the
//     watchdog) and then again at 10.738.
// Whether the deafness was caused by the soft reset, or by what the reader wrote around it, is not
// known: the script makes the hub deaf after a soft reset of the host's, as it happened. The reader that
// never soft-resets a healthy hub is therefore not hit by it, and a reader that does is: the point of
// the replay is the difference, and that the deaf hub is then left alone until it heals.
inline void script_pivot_capture(SimHub& h) {
  h.reboot_at[0] = 3436 * kMs;
  h.reboot_at[1] = 10738 * kMs;
  h.n_reboot_at = 2;
  h.write_nak_from[0] = 3604 * kMs;
  h.write_nak_to[0] = 3640 * kMs;
  h.n_write_nak = 1;
  h.deaf_after_host_reset_to = 10280 * kMs;
}

// The gyro's gaps, as the reader delivered it.
struct GapProbe {
  std::int64_t from = 0;      // gaps are measured from the first sample at or after this time
  std::int64_t last = 0;
  std::int64_t max_gap = 0;
  std::int64_t gap_after = 0;  // when the longest gap began
  std::int64_t first[kMaxReportId] = {};
  std::int64_t last_of[kMaxReportId] = {};
  int count[kMaxReportId] = {};
};

// Runs the driver on the hub's clock until t_end. Mirrors what roverslam's IMU thread does: step, then
// sleep until the time step() asked for.
template <class D>
void run(D& drv, SimHub& hub, std::int64_t t_end, GapProbe* p) {
  while (hub.now < t_end) {
    const std::int64_t next = drv.step([&](const Event& e, std::int64_t packet_ns) {
      if (e.kind != EventKind::kSample || e.sample.report_id >= kMaxReportId) return;
      const std::uint8_t id = e.sample.report_id;
      if (p->count[id]++ == 0 || p->first[id] == 0) p->first[id] = packet_ns;
      p->last_of[id] = packet_ns;
      if (id == kReportGyroscope && packet_ns >= p->from) {
        if (p->last >= p->from && p->last != 0 && packet_ns - p->last > p->max_gap) {
          p->max_gap = packet_ns - p->last;
          p->gap_after = p->last;
        }
        p->last = packet_ns;
      }
    });
    hub.now = next > hub.now ? next : hub.now + 1000000;
  }
}

}  // namespace sim
}  // namespace bno08x
}  // namespace rover

#endif  // ROVER_IMU_SIM_HUB_HPP
