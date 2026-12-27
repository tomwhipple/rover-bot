// Host test of the BNO085 reader (pi/imu/bno08x.hpp): the parser and encoder against REAL packets
// captured from the rover's sensor (capture_fixture.hpp) and against hand-built edge cases, exact
// Q-point conversions, no allocation while parsing, and the driver's bring-up and recovery state
// machine on a fake bus (including the failures seen on the real bus: bit flips, an all-ones packet,
// a sensor that restarts by itself, one that stops answering).
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <new>
#include <string>
#include <vector>

#include "bno08x.hpp"
#include "capture_fixture.hpp"
#include "restart_log.hpp"
#include "sim_hub.hpp"

namespace {

std::size_t g_allocations = 0;

}  // namespace

// Counting replacements for the global allocation functions: parsing and the driver must not
// allocate after construction.
void* operator new(std::size_t n) {
  ++g_allocations;
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}

void* operator new[](std::size_t n) {
  ++g_allocations;
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}

void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

namespace {

using namespace rover::bno08x;

int failures = 0;

// The values shown on a failure are converted explicitly: the counters are unsigned 64-bit.
template <class A = int, class B = int>
void check(bool ok, const char* what, A got = 0, B want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %lld, want %lld)\n", what, static_cast<long long>(got),
                 static_cast<long long>(want));
    failures++;
  }
}

template <class A, class B>
void check_eq(A got, B want, const char* what) {
  check(static_cast<long long>(got) == static_cast<long long>(want), what, got, want);
}

void check_near(double got, double want, double tol, const char* what) {
  if (!(std::fabs(got - want) <= tol)) {
    std::fprintf(stderr, "FAIL: %s (got %.9g, want %.9g)\n", what, got, want);
    failures++;
  }
}

// ---------------------------------------------------------------------------------------------
// Packet builders for the hand-made cases

class Pkt {
 public:
  Pkt(std::uint8_t channel, std::uint8_t seq) {
    b_[2] = channel;
    b_[3] = seq;
    n_ = kHeaderSize;
  }
  Pkt& u8(std::uint8_t v) {
    b_[n_++] = v;
    return *this;
  }
  Pkt& u16(std::uint16_t v) { return u8(static_cast<std::uint8_t>(v & 0xFFu)).u8(static_cast<std::uint8_t>(v >> 8)); }
  Pkt& u32(std::uint32_t v) { return u16(static_cast<std::uint16_t>(v & 0xFFFFu)).u16(static_cast<std::uint16_t>(v >> 16)); }
  Pkt& timebase(std::uint32_t ticks) { return u8(kReportTimebase).u32(ticks); }
  // A sensor report: id, sequence, status byte, delay byte, then 16-bit values.
  Pkt& report(std::uint8_t id, std::uint8_t seq, std::uint8_t status, std::uint8_t delay,
              std::initializer_list<std::int16_t> values) {
    u8(id).u8(seq).u8(status).u8(delay);
    for (const std::int16_t v : values) u16(static_cast<std::uint16_t>(v));
    return *this;
  }
  // Finishes the length field (with the continuation bit when asked) and returns the bytes.
  const std::uint8_t* data(bool continuation = false) {
    b_[0] = static_cast<std::uint8_t>(n_ & 0xFFu);
    b_[1] = static_cast<std::uint8_t>(((n_ >> 8) & 0x7Fu) | (continuation ? 0x80u : 0u));
    return b_;
  }
  std::size_t size() const { return n_; }

 private:
  std::uint8_t b_[512] = {};
  std::size_t n_ = 0;
};

struct Collected {
  Event ev[16];
  int n = 0;
};

ParseResult parse_into(const std::uint8_t* p, std::size_t len, Collected* c) {
  c->n = 0;
  return parse_packet(p, len, [&](const Event& e) {
    if (c->n < 16) c->ev[c->n] = e;
    ++c->n;
  });
}

// ---------------------------------------------------------------------------------------------
// Framing and encoding

void test_header() {
  const std::uint8_t h1[4] = {0x14, 0x81, 0x00, 0x02};  // the advertisement's header as read from the sensor
  Header h;
  check(parse_header(h1, 4, &h), "header parses");
  check_eq(h.length, 276, "length with bit 15 set is 276");
  check(h.continuation, "continuation bit read");
  check_eq(h.channel, 0, "channel");
  check_eq(h.sequence, 2, "sequence");
  check(!header_says_nothing(h), "276 is something");

  const std::uint8_t h2[4] = {0x13, 0x00, 0x03, 0x05};
  check(parse_header(h2, 4, &h) && h.length == 19 && !h.continuation, "plain header");
  const std::uint8_t h3[4] = {0xFF, 0x7F, 0x03, 0x00};
  check(parse_header(h3, 4, &h) && h.length == 0x7FFF && header_says_nothing(h), "length 0x7FFF is nothing");
  const std::uint8_t h4[4] = {0xFF, 0xFF, 0xFF, 0xFF};  // a floating bus
  check(parse_header(h4, 4, &h) && header_says_nothing(h) && h.continuation, "all ones is nothing");
  const std::uint8_t h5[4] = {0x00, 0x00, 0x00, 0x00};  // what an idle sensor answers
  check(parse_header(h5, 4, &h) && header_says_nothing(h), "length 0 is nothing");
  const std::uint8_t h6[4] = {0x00, 0x01, 0x02, 0x00};  // 256: the MSB is the high byte
  check(parse_header(h6, 4, &h) && h.length == 256, "length MSB");
  check(!parse_header(h1, 3, &h), "three bytes are not a header");
  check(!parse_header(nullptr, 4, &h), "null is not a header");
}

void test_encode() {
  std::uint8_t out[64];
  const std::uint8_t pl[2] = {0xF9, 0x00};
  check_eq(static_cast<long long>(encode_packet(out, sizeof out, 2, 0x10, pl, 2)), 6, "product id request packet size");
  const std::uint8_t want[6] = {0x06, 0x00, 0x02, 0x10, 0xF9, 0x00};  // as sent on the device
  check(std::memcmp(out, want, 6) == 0, "product id request bytes");
  check_eq(static_cast<long long>(encode_packet(out, 5, 2, 0, pl, 2)), 0, "does not fit");
  check_eq(static_cast<long long>(encode_packet(out, sizeof out, 2, 0, nullptr, 2)), 0, "null payload");
  check_eq(static_cast<long long>(encode_packet(out, sizeof out, 2, 0, nullptr, 0)), 4, "empty payload is a bare header");

  std::uint8_t sf[kSetFeatureSize];
  encode_set_feature(sf, kReportGameRotationVector, 10000);
  const std::uint8_t want_sf[17] = {0xFD, 0x08, 0x00, 0x00, 0x00, 0x10, 0x27, 0x00, 0x00,
                                    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  check(std::memcmp(sf, want_sf, 17) == 0, "set feature bytes (10 ms = 0x2710 us)");
  encode_set_feature(sf, kReportGyroscope, 2500, 0x01020304, 0x05, 0x0607, 0x08090A0B);
  const std::uint8_t want_sf2[17] = {0xFD, 0x02, 0x05, 0x07, 0x06, 0xC4, 0x09, 0x00, 0x00,
                                     0x04, 0x03, 0x02, 0x01, 0x0B, 0x0A, 0x09, 0x08};
  check(std::memcmp(sf, want_sf2, 17) == 0, "set feature fields are little endian");

  // A packet of 0x7FFF bytes is the most the 15-bit field holds; one more is refused.
  static std::uint8_t big[0x8010];
  static std::uint8_t src[0x8010];
  check_eq(static_cast<long long>(encode_packet(big, sizeof big, 3, 0, src, 0x7FFF - 4)), 0x7FFF, "largest packet");
  check_eq(static_cast<long long>(encode_packet(big, sizeof big, 3, 0, src, 0x7FFF - 3)), 0, "length over 15 bits");
}

// ---------------------------------------------------------------------------------------------
// Decoding

void test_q_points() {
  // Exact values: every Q-point conversion divides by a power of two, so they are exact in double.
  Pkt p(kChannelSensor, 0);
  p.timebase(0)
      .report(kReportAccelerometer, 1, 3, 0, {0x7FFF, -32768, 256})
      .report(kReportGyroscope, 2, 2, 0, {0x7FFF, -32768, 512})
      .report(kReportGameRotationVector, 3, 1, 0, {16384, -16384, 8192, 1})
      .report(kReportGravity, 4, 0, 0, {-2510, 0, 2510})
      .report(kReportLinearAcceleration, 5, 0, 0, {256, 128, 64})
      .report(kReportRotationVector, 6, 0, 0, {1, 2, 3, 16384, 4096});
  Collected c;
  const ParseResult r = parse_into(p.data(), p.size(), &c);
  check_eq(static_cast<long long>(r.status), static_cast<long long>(ParseStatus::kOk), "q: status ok");
  check_eq(c.n, 6, "q: six events");
  check_eq(c.ev[0].sample.report_id, kReportAccelerometer, "accel id");
  check_eq(c.ev[0].sample.accuracy, 3, "accel accuracy");
  check_eq(c.ev[0].sample.sequence, 1, "accel sequence");
  check_eq(c.ev[0].sample.count, 3, "accel count");
  check_near(c.ev[0].sample.v[0], 32767.0 / 256.0, 0, "accel Q8 max");
  check_near(c.ev[0].sample.v[1], -128.0, 0, "accel Q8 min");
  check_near(c.ev[0].sample.v[2], 1.0, 0, "accel 256 = 1 m/s^2");
  check_near(c.ev[1].sample.v[0], 32767.0 / 512.0, 0, "gyro Q9 max");
  check_near(c.ev[1].sample.v[1], -64.0, 0, "gyro Q9 min");
  check_near(c.ev[1].sample.v[2], 1.0, 0, "gyro 512 = 1 rad/s");
  check_eq(c.ev[2].sample.count, 4, "grv count");
  check_near(c.ev[2].sample.v[0], 1.0, 0, "grv Q14 one");
  check_near(c.ev[2].sample.v[1], -1.0, 0, "grv Q14 minus one");
  check_near(c.ev[2].sample.v[2], 0.5, 0, "grv Q14 half");
  check_near(c.ev[2].sample.v[3], 1.0 / 16384.0, 0, "grv Q14 one lsb");
  check_eq(c.ev[2].sample.raw[3], 1, "raw kept");
  check_near(c.ev[3].sample.v[0], -2510.0 / 256.0, 0, "gravity Q8");
  check_near(c.ev[4].sample.v[0], 1.0, 0, "linear acceleration Q8");
  check_near(c.ev[5].sample.v[3], 1.0, 0, "rotation vector real part");
  check_near(c.ev[5].sample.accuracy_estimate, 1.0, 0, "rotation vector accuracy Q12");
  check_near(c.ev[0].sample.accuracy_estimate, 0.0, 0, "no accuracy estimate on the accelerometer");
}

void test_status_and_delay() {
  // status bits 1:0 accuracy, bits 7:2 the high part of the 14-bit delay; the next byte the low part.
  Pkt p(kChannelSensor, 0);
  p.timebase(0x12345).report(kReportGyroscope, 7, 0xFE, 0xA5, {0, 0, 0});
  Collected c;
  parse_into(p.data(), p.size(), &c);
  check_eq(c.n, 1, "delay: one event");
  check_eq(c.ev[0].sample.accuracy, 2, "accuracy is status & 3");
  check_eq(c.ev[0].sample.delay_ticks, (0xFE >> 2) * 256 + 0xA5, "delay is 14 bits");
  check_eq(c.ev[0].sample.base_ticks, 0x12345, "base ticks");
  check(c.ev[0].sample.has_base, "has base");
  const std::int64_t t = sample_time_ns(1000000000, c.ev[0].sample);
  check_eq(t, 1000000000LL - 0x12345LL * 100000 + ((0xFE >> 2) * 256 + 0xA5) * 100000LL, "sample time = packet - base + delay");

  // A report before any timebase has none.
  Pkt q(kChannelSensor, 0);
  q.report(kReportGyroscope, 0, 0, 0, {0, 0, 0});
  parse_into(q.data(), q.size(), &c);
  check(c.n == 1 && !c.ev[0].sample.has_base && c.ev[0].sample.base_ticks == 0, "no timebase, no base");
}

void test_several_reports_and_edges() {
  Collected c;
  // Several reports in one packet, in the order the sensor sent them, with the timebase first.
  Pkt p(kChannelSensor, 9);
  p.timebase(5)
      .report(kReportGyroscope, 10, 2, 0, {1, 2, 3})
      .report(kReportGameRotationVector, 20, 3, 4, {0, 0, 0, 16384})
      .report(kReportAccelerometer, 30, 2, 0, {0, 0, 2511});
  ParseResult r = parse_into(p.data(), p.size(), &c);
  check_eq(static_cast<long long>(r.status), static_cast<long long>(ParseStatus::kOk), "several: ok");
  check_eq(r.events, 3, "several: three events");
  check_eq(r.skipped, 1, "several: the timebase skipped");
  check(c.ev[0].sample.report_id == 2 && c.ev[1].sample.report_id == 8 && c.ev[2].sample.report_id == 1,
        "several: order kept");
  check_eq(c.ev[1].sample.delay_ticks, 4, "several: per-report delay");

  // Continuation bit: the length is still read from the low 15 bits and the reports still parse.
  r = parse_into(p.data(true), p.size(), &c);
  check(r.status == ParseStatus::kOk && c.n == 3, "continuation bit does not change the length");

  // A packet longer than its header says (a read that pads with zeros) parses by the header.
  std::uint8_t padded[64] = {};
  std::memcpy(padded, p.data(), p.size());
  r = parse_into(padded, sizeof padded, &c);
  check(r.status == ParseStatus::kOk && c.n == 3, "zero padding after the packet is ignored");

  // The padding is not read as reports even when it is not zero (a stale buffer).
  std::memset(padded + p.size(), 0xEE, sizeof padded - p.size());
  r = parse_into(padded, sizeof padded, &c);
  check(r.status == ParseStatus::kOk && c.n == 3, "bytes after the length are not parsed");

  // Split / short packets: the header says more than there is.
  r = parse_into(p.data(), p.size() - 1, &c);
  check_eq(static_cast<long long>(r.status), static_cast<long long>(ParseStatus::kTruncated), "short packet");
  r = parse_into(p.data(), 3, &c);
  check_eq(static_cast<long long>(r.status), static_cast<long long>(ParseStatus::kBadHeader), "three bytes");
  const std::uint8_t tiny[4] = {0x03, 0x00, 0x03, 0x00};
  r = parse_into(tiny, 4, &c);
  check_eq(static_cast<long long>(r.status), static_cast<long long>(ParseStatus::kBadHeader), "length under 4");

  // A report cut off by the end of the packet: the header's length is honest but the last report is short.
  Pkt s(kChannelSensor, 0);
  s.timebase(1).report(kReportAccelerometer, 0, 0, 0, {1, 2});  // 2 values, needs 3
  r = parse_into(s.data(), s.size(), &c);
  check_eq(static_cast<long long>(r.status), static_cast<long long>(ParseStatus::kTruncatedReport), "cut-off report");
  check_eq(r.bad_report, kReportAccelerometer, "the cut report is named");
  check_eq(c.n, 0, "nothing delivered from it");

  // An unknown report id ends the walk (its length is not known); what came before is delivered.
  Pkt u(kChannelSensor, 0);
  u.timebase(1).report(kReportGyroscope, 0, 0, 0, {1, 2, 3}).u8(0x7B).u8(1).u8(2).u8(3).report(kReportAccelerometer, 1, 0, 0, {1, 2, 3});
  r = parse_into(u.data(), u.size(), &c);
  check_eq(static_cast<long long>(r.status), static_cast<long long>(ParseStatus::kUnknownReport), "unknown id");
  check_eq(r.bad_report, 0x7B, "unknown id named");
  check_eq(c.n, 1, "the report before it was delivered");

  // A known report the reader does not decode is skipped by its length: the one after it is read.
  Pkt k(kChannelSensor, 0);
  k.timebase(1).report(kReportMagnetometer, 0, 0, 0, {1, 2, 3}).report(kReportGyroscope, 1, 0, 0, {4, 5, 6});
  r = parse_into(k.data(), k.size(), &c);
  check(r.status == ParseStatus::kOk && c.n == 2 && c.ev[0].kind == EventKind::kOther && c.ev[1].sample.raw[0] == 4,
        "magnetometer skipped by length");
  Pkt g(kChannelSensor, 0);  // the 16-byte uncalibrated gyro, then a gyro
  g.timebase(1).report(0x07, 0, 0, 0, {1, 2, 3, 4, 5, 6}).report(kReportGyroscope, 1, 0, 0, {7, 8, 9});
  r = parse_into(g.data(), g.size(), &c);
  check(r.status == ParseStatus::kOk && c.n == 2 && c.ev[1].sample.raw[0] == 7, "uncalibrated gyro skipped by length");

  // A rebase (0xFA) is skipped, not applied.
  Pkt b(kChannelSensor, 0);
  b.timebase(100).u8(kReportRebase).u32(7).report(kReportGyroscope, 1, 0, 0, {7, 8, 9});
  r = parse_into(b.data(), b.size(), &c);
  check(r.status == ParseStatus::kOk && c.n == 1 && c.ev[0].sample.base_ticks == 100 && r.skipped == 2, "rebase skipped");

  // A sensor report id on the control channel is not a sensor report.
  Pkt x(kChannelControl, 0);
  x.report(kReportGyroscope, 0, 0, 0, {1, 2, 3});
  r = parse_into(x.data(), x.size(), &c);
  check_eq(static_cast<long long>(r.status), static_cast<long long>(ParseStatus::kUnknownReport), "no sensor reports on control");

  // Channel 0 (the advertisement) and the executable channel.
  Pkt a(kChannelCommand, 0);
  a.u8(0).u8(1).u8(4).u32(0x80000000u);
  r = parse_into(a.data(), a.size(), &c);
  check(r.status == ParseStatus::kOk && c.n == 0, "the advertisement is not decoded");
  Pkt e(kChannelExecutable, 0);
  e.u8(1);
  r = parse_into(e.data(), e.size(), &c);
  check(r.status == ParseStatus::kOk && c.n == 1 && c.ev[0].kind == EventKind::kResetComplete, "reset complete");
}

// ---------------------------------------------------------------------------------------------
// The real capture

struct Replay {
  int rx = 0, tx = 0, errors = 0;
  int samples[0x30] = {};
  int bad = 0, product_ids = 0, features = 0, resets = 0, implausible = 0;
};

void test_real_capture() {
  RawReader rd(fixture::kCapture, sizeof fixture::kCapture);
  check(rd.ok(), "fixture magic");
  RawRecord rec;
  Replay rp;
  int n = 0;
  std::int64_t last_t = -1;
  std::uint8_t expect_seq[8] = {0x10, 0, 0, 0, 0, 0, 0, 0};
  ProductId pid;
  bool have_pid = false;
  double accel_min = 1e9, accel_max = 0, gyro_max = 0, quat_dev = 0;
  int accel_n = 0, gyro_n = 0, grv_n = 0;
  const std::size_t allocations_before = g_allocations;
  while (rd.next(&rec)) {
    ++n;
    check(rec.t_ns >= last_t || n > 57, "fixture times do not go back (but the two extras)");
    last_t = rec.t_ns;
    if (rec.direction == 2) {
      ++rp.errors;
      check_eq(rec.length, 1, "error record carries the errno");
      check_eq(rec.packet[0], 5, "errno is EIO");
      continue;
    }
    if (rec.direction == 1) {
      ++rp.tx;
      // What we wrote on the device is what our encoders produce, byte for byte.
      Header h;
      check(parse_header(rec.packet, rec.length, &h), "tx header");
      std::uint8_t out[64];
      std::uint8_t payload[kSetFeatureSize];
      if (rec.packet[4] == kReportProductIdRequest) {
        encode_product_id_request(payload);
        check(encode_packet(out, sizeof out, h.channel, h.sequence, payload, kProductIdRequestSize) == rec.length &&
                  std::memcmp(out, rec.packet, rec.length) == 0,
              "product id request equals the captured one");
      } else {
        const std::uint32_t us = get_u32(rec.packet + 9);
        encode_set_feature(payload, rec.packet[5], us);
        check(encode_packet(out, sizeof out, h.channel, h.sequence, payload, kSetFeatureSize) == rec.length &&
                  std::memcmp(out, rec.packet, rec.length) == 0,
              "set feature equals the captured one");
        check_eq(us, 10000, "captured set feature interval");
      }
      check_eq(h.sequence, expect_seq[0]++, "tx sequence counts up");
      continue;
    }
    ++rp.rx;
    const ParseResult r = parse_packet(rec.packet, rec.length, [&](const Event& e) {
      switch (e.kind) {
        case EventKind::kSample: {
          const Sample& s = e.sample;
          ++rp.samples[s.report_id];
          if (!plausible(s)) {
            // The one report in the capture with a flipped bit 7 in a value (accelerometer x
            // 0x7FA8 for 0xFFA8, 127.7 m/s^2): the driver drops it.
            ++rp.implausible;
            check(s.report_id == kReportAccelerometer && s.raw[0] == 0x7FA8, "the implausible report is the flipped accelerometer one");
            break;
          }
          if (s.report_id == kReportAccelerometer) {
            const double m = std::sqrt(s.v[0] * s.v[0] + s.v[1] * s.v[1] + s.v[2] * s.v[2]);
            accel_min = std::fmin(accel_min, m);
            accel_max = std::fmax(accel_max, m);
            ++accel_n;
          } else if (s.report_id == kReportGyroscope) {
            gyro_max = std::fmax(gyro_max, std::sqrt(s.v[0] * s.v[0] + s.v[1] * s.v[1] + s.v[2] * s.v[2]));
            ++gyro_n;
          } else {
            const double q = std::sqrt(s.v[0] * s.v[0] + s.v[1] * s.v[1] + s.v[2] * s.v[2] + s.v[3] * s.v[3]);
            quat_dev = std::fmax(quat_dev, std::fabs(q - 1.0));
            ++grv_n;
          }
          break;
        }
        case EventKind::kProductId:
          if (!have_pid) pid = e.product;
          have_pid = true;
          ++rp.product_ids;
          break;
        case EventKind::kFeatureResponse:
          ++rp.features;
          break;
        case EventKind::kResetComplete:
          ++rp.resets;
          break;
        case EventKind::kOther:
          break;
      }
    });
    if (r.status != ParseStatus::kOk) ++rp.bad;
  }
  check_eq(static_cast<long long>(g_allocations - allocations_before), 0, "parsing the real capture allocates nothing");
  check(rd.ok(), "fixture ends on a record boundary");
  check_eq(n, 59, "records in the fixture");
  check_eq(rp.errors, 4, "failed reads");
  check_eq(rp.tx, 4, "written packets");
  check_eq(rp.rx, 51, "packets read");
  check_eq(rp.resets, 1, "reset complete");
  check_eq(rp.product_ids, 4, "product id responses (one packet of one, one of three)");
  check_eq(rp.features, 3, "get feature responses");
  check_eq(rp.bad, 3, "the corrupt packets (0x7B for 0xFB twice; all ones) are refused");
  check_eq(rp.implausible, 1, "one report with a flipped bit in a value");
  check(have_pid, "product id seen");
  check_eq(pid.reset_cause, 2, "reset cause");
  check_eq(pid.sw_major, 3, "firmware major");
  check_eq(pid.sw_minor, 2, "firmware minor");
  check_eq(pid.sw_patch, 13, "firmware patch");
  check_eq(pid.part_number, 10004148, "part number");
  check_eq(pid.build_number, 6, "build number");
  check(accel_n >= 12 && gyro_n >= 12 && grv_n >= 12, "samples of all three reports", accel_n, 12);
  // The rover was stationary: the accelerometer reads gravity (9.81, within the sensor's own error),
  // the gyroscope reads next to nothing, the quaternion has length one.
  check(accel_min > 9.6 && accel_max < 10.0, "gravity magnitude in the capture", static_cast<long long>(accel_min * 100), 981);
  check(gyro_max < 0.05, "gyro near zero at rest", static_cast<long long>(gyro_max * 1000), 0);
  check(quat_dev < 0.001, "quaternion length is one", static_cast<long long>(quat_dev * 1e6), 0);
}

// Exact decoding of the first sample of each kind in the capture (hand-computed from its bytes).
void test_real_first_samples() {
  RawReader rd(fixture::kCapture, sizeof fixture::kCapture);
  RawRecord rec;
  bool got[0x30] = {};
  while (rd.next(&rec)) {
    if (rec.direction != 0 || rec.packet[2] != kChannelSensor) continue;
    parse_packet(rec.packet, rec.length, [&](const Event& e) {
      if (e.kind != EventKind::kSample || got[e.sample.report_id]) return;
      got[e.sample.report_id] = true;
      const Sample& s = e.sample;
      if (s.report_id == kReportAccelerometer) {  // 01 00 02 00 a8ff f6ff b109, timebase 0x4a
        check_eq(s.sequence, 0, "first accel sequence");
        check_eq(s.accuracy, 2, "first accel accuracy");
        check_eq(s.base_ticks, 0x4a, "first accel base");
        check_near(s.v[0], -88.0 / 256.0, 0, "first accel x");
        check_near(s.v[1], -10.0 / 256.0, 0, "first accel y");
        check_near(s.v[2], 2481.0 / 256.0, 0, "first accel z = 9.69 m/s^2");
      } else if (s.report_id == kReportGyroscope) {  // 02 01 00 00 0100 0000 ffff
        check_eq(s.sequence, 1, "first gyro sequence");
        check_near(s.v[0], 1.0 / 512.0, 0, "first gyro x");
        check_near(s.v[2], -1.0 / 512.0, 0, "first gyro z");
      } else if (s.report_id == kReportGameRotationVector) {  // 08 01 03 00 dfff 2201 0000 fd3f
        check_eq(s.sequence, 1, "first grv sequence");
        check_eq(s.accuracy, 3, "first grv accuracy");
        check_near(s.v[0], -33.0 / 16384.0, 0, "first grv i");
        check_near(s.v[1], 290.0 / 16384.0, 0, "first grv j");
        check_near(s.v[3], 16381.0 / 16384.0, 0, "first grv real");
      }
    });
  }
  check(got[kReportAccelerometer] && got[kReportGyroscope] && got[kReportGameRotationVector], "all three first samples found");
}

void test_plausible() {
  Sample s;
  s.report_id = kReportAccelerometer;
  s.count = 3;
  s.v[2] = 9.8;
  check(plausible(s), "gravity is plausible");
  s.v[0] = 127.0;  // 0x7F in the high byte of a -88 raw: a flipped bit 7
  check(!plausible(s), "a flipped sign bit is not");
  s.report_id = kReportGyroscope;
  s.v[0] = 0.01;
  s.v[1] = s.v[2] = 0;
  check(plausible(s), "a still gyro is plausible");
  s.v[0] = 63.99;
  check(!plausible(s), "a gyro over 2000 deg/s is not");
  s.report_id = kReportGameRotationVector;
  s.count = 4;
  s.v[0] = s.v[1] = s.v[2] = 0;
  s.v[3] = 1.0;
  check(plausible(s), "unit quaternion");
  s.v[3] = 0.99;
  check(!plausible(s), "quaternion of length 0.99 is not");
  s.v[3] = 1.0;
  s.has_base = true;
  s.base_ticks = 0x8000;
  check(!plausible(s), "a timebase of 3 s is not");
}

void test_raw_format() {
  std::uint8_t buf[64];
  const std::uint8_t pkt[5] = {1, 2, 3, 4, 5};
  const std::size_t n = encode_raw_record(buf, sizeof buf, -5, 1, pkt, 5);
  check_eq(static_cast<long long>(n), 17, "raw record size");
  check_eq(buf[0], 0xFB, "time is little endian two's complement");
  check_eq(buf[7], 0xFF, "negative time");
  std::uint8_t file[8 + 17];
  std::memcpy(file, kRawMagic, 8);
  std::memcpy(file + 8, buf, 17);
  RawReader r(file, sizeof file);
  RawRecord rec;
  check(r.next(&rec), "record read back");
  check(rec.t_ns == -5 && rec.direction == 1 && rec.length == 5 && rec.packet[4] == 5, "record fields");
  check(!r.next(&rec) && r.ok(), "clean end");
  RawReader cut(file, sizeof file - 1);
  check(!cut.next(&rec) && !cut.ok(), "a record cut short is reported");
  RawReader bad(file + 1, sizeof file - 1);
  check(!bad.ok(), "wrong magic");
  check_eq(static_cast<long long>(encode_raw_record(buf, 10, 0, 0, pkt, 5)), 0, "raw record does not fit");
}

// ---------------------------------------------------------------------------------------------
// The driver on a fake bus

// What the fake sensor says; the bytes are the real ones from the capture where there is one.
class FakeBus {
 public:
  static constexpr std::size_t kQueue = 64;
  static constexpr std::size_t kMax = 320;

  std::int64_t now = 0;
  // Behaviour switches.
  std::int64_t nack_until = 0;       // every transfer fails until then
  bool silent = false;               // streaming stops (the sensor is alive but sends nothing)
  bool dead = false;                 // never answers (reads and writes fail)
  std::int64_t reboot_ns = 90000000;  // NACK time after a reset
  std::uint8_t start_seq[0x30] = {};  // the next sequence number of each report
  // Logs.
  struct Op {
    std::int64_t t;
    bool write;
    std::uint8_t channel;
    std::uint8_t first;  // first payload byte of a write
    std::uint32_t interval;
  };
  static constexpr std::size_t kOps = 4096;
  Op ops[kOps];
  std::size_t n_ops = 0;
  int reads = 0;
  int soft_resets = 0;
  int pid_requests = 0;
  int set_features[0x30] = {};
  int last_interval[0x30] = {};
  // One-shot injections for the next read.
  int inject_oversize = 0;
  int inject_error = 0;

  std::int64_t now_ns() { return now; }

  ReadResult read_packet(std::uint8_t* buf, std::size_t cap) {
    ++reads;
    log(false, 0, 0, 0);
    now += 300000;  // a poll costs bus time
    generate();
    ReadResult r;
    r.time_ns = now;
    if (dead || now < nack_until) {
      r.status = IoStatus::kError;
      return r;
    }
    if (inject_error > 0) {
      --inject_error;
      r.status = IoStatus::kError;
      return r;
    }
    if (inject_oversize > 0) {
      --inject_oversize;
      r.status = IoStatus::kOversize;
      r.length = 0x6000;
      return r;
    }
    if (head_ == tail_) {
      r.status = IoStatus::kNone;
      return r;
    }
    const Slot& s = q_[head_ % kQueue];
    if (s.len > cap) {
      r.status = IoStatus::kOversize;
      r.length = s.len;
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
    now += 500000;
    Header h;
    parse_header(pkt, len, &h);
    const std::uint8_t first = len > 4 ? pkt[4] : 0;
    const std::uint32_t interval = (h.channel == kChannelControl && first == kReportSetFeature && len >= 13) ? get_u32(pkt + 9) : 0;
    log(true, h.channel, first, interval);
    if (dead || now < nack_until) return false;
    if (h.channel == kChannelExecutable && first == 0x01) {
      ++soft_resets;
      reboot();
      return true;
    }
    if (h.channel == kChannelControl && first == kReportProductIdRequest) {
      ++pid_requests;
      // The two real answers from the capture (reset cause 2, firmware 3.2.13).
      static const std::uint8_t a[20] = {0x14, 0x80, 0x02, 0x03, 0xf8, 0x02, 0x03, 0x02, 0xb4, 0xa6,
                                         0x98, 0x00, 0x06, 0x00, 0x00, 0x00, 0x0d, 0x00, 0x00, 0x00};
      push(a, sizeof a);
      return true;
    }
    if (h.channel == kChannelControl && first == kReportSetFeature) {
      const std::uint8_t id = pkt[5];
      ++set_features[id];
      last_interval[id] = static_cast<int>(interval);
      std::uint8_t p[21] = {0x15, 0x80, 0x02, 0x07, kReportGetFeatureResponse, id, 0, 0, 0};
      put_u32(p + 9, id == kReportAccelerometer && interval == 10000 ? 8000 : interval);  // the hub rounds accel to 8 ms
      push(p, sizeof p);
      enabled[id] = interval != 0;
      if (interval != 0) next_report_ns[id] = now + interval * 1000LL;
      return true;
    }
    return true;
  }

  // The sensor restarts by itself (or after the soft reset): silent for reboot_ns, then the advertisement
  // and "reset complete", with every report off.
  void reboot() {
    head_ = tail_ = 0;
    for (bool& e : enabled) e = false;
    nack_until = now + reboot_ns;
    static const std::uint8_t adv[24] = {0x18, 0x81, 0x00, 0x01, 0x00, 0x01, 0x04, 0x00, 0x00, 0x00, 0x00, 0x80,
                                         0x06, 0x31, 0x2e, 0x30, 0x2e, 0x30, 0x00, 0x02, 0x02, 0x00, 0x01, 0x03};
    static const std::uint8_t rc[5] = {0x05, 0x80, 0x01, 0x01, 0x01};
    pending_boot_ = true;
    (void)adv;
    (void)rc;
  }

  bool enabled[0x30] = {};
  std::int64_t next_report_ns[0x30] = {};

  // Queues one hand-made packet for the next reads.
  void push(const std::uint8_t* p, std::size_t len) {
    if (head_ + kQueue == tail_) ++head_;  // the sensor's FIFO overflows: oldest dropped
    Slot& s = q_[tail_ % kQueue];
    s.len = len;
    std::memcpy(s.b, p, len);
    ++tail_;
  }

  // Each enabled report at its interval, batched into one packet per call as the sensor does.
  void generate() {
    if (pending_boot_ && now >= nack_until) {
      pending_boot_ = false;
      static const std::uint8_t adv[24] = {0x18, 0x81, 0x00, 0x01, 0x00, 0x01, 0x04, 0x00, 0x00, 0x00, 0x00, 0x80,
                                           0x06, 0x31, 0x2e, 0x30, 0x2e, 0x30, 0x00, 0x02, 0x02, 0x00, 0x01, 0x03};
      static const std::uint8_t rc[5] = {0x05, 0x80, 0x01, 0x01, 0x01};
      push(adv, sizeof adv);
      push(rc, sizeof rc);
      boot_pushed_ = true;
    }
    if (silent || now < nack_until || dead) return;
    Pkt p(kChannelSensor, 0);
    p.timebase(30);
    bool any = false;
    for (std::uint8_t id = 0; id < 0x30; ++id) {
      if (!enabled[id]) continue;
      const std::int64_t period = (id == kReportAccelerometer ? 8000 : last_interval[id]) * 1000LL;
      while (next_report_ns[id] <= now) {
        const std::uint8_t seq = start_seq[id]++;
        if (id == kReportGameRotationVector) p.report(id, seq, 3, 0, {0, 0, 0, 16384});
        else if (id == kReportGyroscope) p.report(id, seq, 3, 0, {0, 0, 0});
        else p.report(id, seq, 3, 0, {0, 0, 2511});
        next_report_ns[id] += period;
        any = true;
        if (p.size() > 200) break;
      }
    }
    if (any) {
      const std::uint8_t* d = p.data(true);
      push(d, p.size());
    }
  }

 private:
  struct Slot {
    std::uint8_t b[kMax];
    std::size_t len;
  };
  void log(bool write, std::uint8_t channel, std::uint8_t first, std::uint32_t interval) {
    if (n_ops < kOps) ops[n_ops++] = Op{now, write, channel, first, interval};
  }
  Slot q_[kQueue];
  std::size_t head_ = 0, tail_ = 0;
  bool pending_boot_ = false;
  bool boot_pushed_ = false;
};

struct Counts {
  int samples[0x30] = {};
  int product = 0;
  int resets = 0;
};

// Runs the driver until the fake clock passes t_end.
template <class D>
void run_until(D& drv, FakeBus& bus, std::int64_t t_end, Counts* c) {
  while (bus.now < t_end) {
    const std::int64_t next = drv.step([&](const Event& e, std::int64_t) {
      if (e.kind == EventKind::kSample) ++c->samples[e.sample.report_id];
      if (e.kind == EventKind::kProductId) ++c->product;
      if (e.kind == EventKind::kResetComplete) ++c->resets;
    });
    bus.now = next > bus.now ? next : bus.now + 1000;
  }
}

constexpr std::int64_t kMs = 1000000;
constexpr std::int64_t kSec = 1000000000;

void test_driver_bringup() {
  FakeBus bus;
  bus.start_seq[kReportGyroscope] = 250;  // the sequence wraps during the run
  Config cfg;
  Bno08x<FakeBus> drv(bus, cfg);
  Counts c;
  const std::size_t allocations_before = g_allocations;
  run_until(drv, bus, 2 * kSec, &c);
  check_eq(static_cast<long long>(g_allocations - allocations_before), 0, "the driver allocates nothing while it runs");
  check_eq(static_cast<long long>(drv.state()), static_cast<long long>(State::kRunning), "running");
  check(drv.has_product_id() && drv.product_id().sw_major == 3 && drv.product_id().sw_minor == 2 &&
            drv.product_id().sw_patch == 13 && drv.product_id().part_number == 10004148,
        "product id read");
  check_eq(bus.pid_requests, 1, "one product id request");
  check_eq(bus.set_features[kReportGameRotationVector], 1, "grv enabled once");
  check_eq(bus.set_features[kReportGyroscope], 1, "gyro enabled once");
  check_eq(bus.set_features[kReportAccelerometer], 1, "accel enabled once");
  check_eq(bus.set_features[kReportGravity], 0, "gravity not enabled");
  check_eq(bus.last_interval[kReportGameRotationVector], 10000, "interval sent");
  check_eq(bus.soft_resets, 0, "no soft reset on a clean start");
  check_eq(drv.stats().attempts, 1, "one attempt");
  check_eq(drv.stats().report[kReportAccelerometer].interval_us, 8000, "the hub's rounded accelerometer interval is kept");
  check(c.samples[kReportGyroscope] > 150 && c.samples[kReportGameRotationVector] > 150 &&
            c.samples[kReportAccelerometer] > 200,
        "samples of all three arrive", c.samples[kReportGyroscope], 150);
  check_eq(static_cast<long long>(drv.stats().report[kReportGyroscope].lost), 0, "nothing lost, the sequence wrapped 255 to 0");
  check_eq(drv.stats().bad_packets, 0, "no bad packets");
  check(drv.stats().report[kReportGyroscope].max_arrival_gap_ns < 40 * kMs, "no gap over 40 ms");

  // Shutdown turns everything off.
  const int sf_before = bus.set_features[kReportGyroscope];
  check(drv.shutdown(), "shutdown accepted");
  check_eq(bus.set_features[kReportGyroscope], sf_before + 1, "gyro turned off");
  check_eq(bus.last_interval[kReportGyroscope], 0, "with interval 0");
  check_eq(bus.last_interval[kReportGravity], 0, "gravity too");
  check_eq(bus.set_features[kReportGravity], 1, "gravity sent off though never on");
  check_eq(static_cast<long long>(drv.state()), static_cast<long long>(State::kStopped), "stopped");
}

// The poll period against the bus cost (#43). On the software bus (i2c-gpio) every wire bit is a busy-wait in
// the kernel, so the reader's transactions per second are CPU. A visit is one header read, the packet read
// again from its start when something is pending, and the drain's last, empty, header read; the hub batches
// what accrued into one packet, so fewer, larger visits carry the same samples. Run on the fake hub for the
// same 20 s at the default (4 ms), a 10 ms poll (the report interval) and the slowest one allowed
// in the rest of this file's cases (30 ms): the same samples arrive, none is lost, and the bus transactions
// per second fall (on the fake hub 600, 350 and 217; on the rover 757 at 4 ms).
struct PollCase {
  double tx_per_s = 0;
  int samples[3] = {};
  std::uint64_t lost[3] = {};
  std::int64_t max_gap_ns = 0;
};
PollCase run_poll_case(std::int64_t poll_ns) {
  FakeBus bus;
  Config cfg;
  cfg.poll_ns = poll_ns;
  Bno08x<FakeBus> drv(bus, cfg);
  Counts c;
  run_until(drv, bus, 2 * kSec, &c);       // bring-up
  const int reads0 = bus.reads;
  const std::uint64_t packets0 = drv.stats().packets;
  const int s0[3] = {c.samples[kReportGameRotationVector], c.samples[kReportGyroscope], c.samples[kReportAccelerometer]};
  run_until(drv, bus, 22 * kSec, &c);      // the 20 s measured
  PollCase r;
  r.tx_per_s = ((bus.reads - reads0) + static_cast<double>(drv.stats().packets - packets0)) / 20.0;
  r.samples[0] = c.samples[kReportGameRotationVector] - s0[0];
  r.samples[1] = c.samples[kReportGyroscope] - s0[1];
  r.samples[2] = c.samples[kReportAccelerometer] - s0[2];
  const std::uint8_t ids[3] = {kReportGameRotationVector, kReportGyroscope, kReportAccelerometer};
  for (int k = 0; k < 3; ++k) {
    r.lost[k] = drv.stats().report[ids[k]].lost;
    r.max_gap_ns = r.max_gap_ns > drv.stats().report[ids[k]].max_arrival_gap_ns ? r.max_gap_ns : drv.stats().report[ids[k]].max_arrival_gap_ns;
  }
  check_eq(static_cast<long long>(drv.state()), static_cast<long long>(State::kRunning), "poll case: running at the end");
  check_eq(drv.stats().restarts, 0, "poll case: the reader never restarted");
  return r;
}

void test_poll_period_cost() {
  const PollCase a = run_poll_case(4 * kMs);
  const PollCase b = run_poll_case(10 * kMs);
  const PollCase d = run_poll_case(30 * kMs);
  std::printf("  poll 4 ms: %.0f transactions/s, samples %d/%d/%d; poll 10 ms: %.0f, samples %d/%d/%d; poll 30 ms: %.0f, samples %d/%d/%d (20 s, grv/gyro/accel)\n",
              a.tx_per_s, a.samples[0], a.samples[1], a.samples[2], b.tx_per_s, b.samples[0], b.samples[1], b.samples[2],
              d.tx_per_s, d.samples[0], d.samples[1], d.samples[2]);
  for (int k = 0; k < 3; ++k) {
    check(b.samples[k] >= a.samples[k] - 1 && b.samples[k] <= a.samples[k] + 1, "poll 10 ms delivers the samples poll 4 ms does", b.samples[k], a.samples[k]);
    check(d.samples[k] >= a.samples[k] - 3 && d.samples[k] <= a.samples[k] + 3, "poll 30 ms delivers the samples poll 4 ms does", d.samples[k], a.samples[k]);
    check_eq(static_cast<long long>(a.lost[k]), 0, "poll 4 ms loses no sample");
    check_eq(static_cast<long long>(b.lost[k]), 0, "poll 10 ms loses no sample");
    check_eq(static_cast<long long>(d.lost[k]), 0, "poll 30 ms loses no sample");
  }
  check(b.tx_per_s < 0.65 * a.tx_per_s, "poll 10 ms needs under 65 % of the bus transactions of poll 4 ms", b.tx_per_s, a.tx_per_s);
  check(d.tx_per_s < b.tx_per_s, "a longer poll costs fewer transactions still", d.tx_per_s, b.tx_per_s);
  check(b.max_gap_ns < 40 * kMs, "poll 10 ms: no arrival gap over 40 ms", b.max_gap_ns / kMs, 40);
  // The default is 4 ms: the stamp is late by half of it on average. 10 ms was tried on the rover on
  // 2026-12-07 and the hub reset itself at motor starts (docs/2026-12-07-imu-own-bus.md).
  check_eq(Config{}.poll_ns, 4 * kMs, "the default poll period is 4 ms");
}

void test_driver_hub_restarts_by_itself() {
  FakeBus bus;
  Config cfg;
  Bno08x<FakeBus> drv(bus, cfg);
  Counts c;
  run_until(drv, bus, kSec, &c);
  check_eq(static_cast<long long>(drv.state()), static_cast<long long>(State::kRunning), "running before");
  const int grv_before = c.samples[kReportGameRotationVector];
  bus.reboot();  // the sensor resets itself
  run_until(drv, bus, 2 * kSec, &c);
  check_eq(static_cast<long long>(drv.state()), static_cast<long long>(State::kRunning), "running again");
  check_eq(drv.stats().unsolicited_resets, 1, "the reset was noticed");
  check_eq(bus.soft_resets, 0, "no soft reset of ours: the hub was alive");
  check_eq(drv.stats().attempts, 2, "two attempts");
  check_eq(bus.set_features[kReportGameRotationVector], 2, "reports enabled again");
  check(c.samples[kReportGameRotationVector] > grv_before + 50, "samples flow again", c.samples[kReportGameRotationVector], grv_before);
  // The wait after the reset: the NACKs of the reboot did not send it to backoff.
  check_eq(drv.stats().restarts, 0, "no failure, no backoff");
}

void test_driver_dead_sensor_backs_off() {
  FakeBus bus;
  bus.dead = true;
  Config cfg;
  Bno08x<FakeBus> drv(bus, cfg);
  Counts c;
  run_until(drv, bus, 30 * kSec, &c);
  check(drv.state() != State::kRunning, "never running");
  check(drv.stats().attempts >= 6 && drv.stats().attempts <= 12, "a handful of attempts, not a spin", drv.stats().attempts, 8);
  check(bus.reads + static_cast<int>(bus.n_ops) < 400, "little bus traffic", static_cast<long long>(bus.n_ops), 400);
  // Between the end of one attempt and the start of the next there is no traffic: find the gaps
  // between consecutive operations and check the long ones double up to the cap.
  std::int64_t prev = bus.ops[0].t;
  std::int64_t gaps[32] = {};
  int ng = 0;
  for (std::size_t i = 1; i < bus.n_ops; ++i) {
    if (bus.ops[i].t - prev > 50 * kMs && ng < 32) gaps[ng++] = bus.ops[i].t - prev;
    prev = bus.ops[i].t;
  }
  check(ng >= 5, "backoff gaps seen", ng, 5);
  check(gaps[0] >= 95 * kMs && gaps[0] < 150 * kMs, "first backoff is 100 ms", gaps[0] / kMs, 100);
  check(gaps[1] >= 195 * kMs && gaps[1] < 250 * kMs, "second is 200 ms", gaps[1] / kMs, 200);
  check(gaps[2] >= 395 * kMs && gaps[2] < 450 * kMs, "third is 400 ms", gaps[2] / kMs, 400);
  check(gaps[ng - 1] >= 4900 * kMs && gaps[ng - 1] < 5200 * kMs, "capped at 5 s", gaps[ng - 1] / kMs, 5000);
  // After the first failure the attempts begin with a soft reset (command 1 on the executable channel).
  int resets_sent = 0;
  for (std::size_t i = 0; i < bus.n_ops; ++i) {
    if (bus.ops[i].write && bus.ops[i].channel == kChannelExecutable && bus.ops[i].first == 0x01) ++resets_sent;
  }
  check(resets_sent >= 4, "later attempts soft-reset", resets_sent, 4);
  check_eq(static_cast<long long>(drv.stats().soft_resets), resets_sent, "and count them");
}

void test_driver_recovers_after_outage() {
  FakeBus bus;
  bus.nack_until = 4 * kSec;  // answers nothing for 4 s, then works
  bus.reboot_ns = 400 * kMs;   // and a soft reset takes 400 ms to come back: longer than the read-error timeout
  Config cfg;
  Bno08x<FakeBus> drv(bus, cfg);
  Counts c;
  run_until(drv, bus, 20 * kSec, &c);
  check_eq(static_cast<long long>(drv.state()), static_cast<long long>(State::kRunning), "recovered");
  check(bus.soft_resets >= 1, "through a soft reset", bus.soft_resets, 1);
  check(c.samples[kReportGameRotationVector] > 300, "samples after the outage", c.samples[kReportGameRotationVector], 300);
  check_eq(drv.consecutive_failures(), 0, "failure count cleared once running");
}

void test_driver_corruption() {
  FakeBus bus;
  Config cfg;
  Bno08x<FakeBus> drv(bus, cfg);
  Counts c;
  run_until(drv, bus, kSec, &c);
  check_eq(static_cast<long long>(drv.state()), static_cast<long long>(State::kRunning), "running");
  const int base_samples = c.samples[kReportGyroscope];
  const std::size_t allocations_before = g_allocations;

  // The real corrupt packets from the capture: 0x7B for 0xFB, and all ones.
  {
    RawReader rd(fixture::kCapture, sizeof fixture::kCapture);
    RawRecord rec;
    int n = 0;
    while (rd.next(&rec)) {
      if (++n >= 58) bus.push(rec.packet, rec.length);
    }
  }
  // Hand-made: a timebase of 3.3 s (bit 15 flipped), an accelerometer of 127 m/s^2, a bad sequence (+128),
  // a quaternion of length 0.99.
  Pkt a(kChannelSensor, 0);
  a.timebase(0x8010).report(kReportGyroscope, 0, 3, 0, {0, 0, 0});
  bus.push(a.data(), a.size());
  Pkt b(kChannelSensor, 0);
  b.timebase(10).report(kReportAccelerometer, 0, 3, 0, {0x7F00, 0, 2511});
  bus.push(b.data(), b.size());
  Pkt q(kChannelSensor, 0);
  q.timebase(10).report(kReportGameRotationVector, 0, 3, 0, {0, 0, 0, 16000});
  bus.push(q.data(), q.size());
  bus.inject_oversize = 2;  // a header read with a flipped length bit
  bus.inject_error = 2;     // two NACKs
  run_until(drv, bus, 2 * kSec, &c);
  check_eq(static_cast<long long>(g_allocations - allocations_before), 0, "corruption handling allocates nothing");
  check_eq(static_cast<long long>(drv.state()), static_cast<long long>(State::kRunning), "still running");
  check_eq(drv.stats().attempts, 1, "no restart for any of it");
  check_eq(drv.stats().bad_packets, 2, "the two real corrupt packets (the last two records) dropped");
  check_eq(drv.stats().implausible, 3, "the three implausible reports dropped (3 s timebase, 127 m/s^2, quaternion length)");
  check_eq(drv.stats().oversize, 2, "oversize header reads counted");
  check_eq(drv.stats().read_errors, 2, "NACKs counted");
  check(c.samples[kReportGyroscope] > base_samples + 80, "the stream went on", c.samples[kReportGyroscope], base_samples);

  // A report counter that jumps by exactly 128 is a flipped bit: dropped, not counted as 128 lost.
  const std::uint64_t lost_before = drv.stats().report[kReportGyroscope].lost;
  const std::uint8_t next_seq = bus.start_seq[kReportGyroscope];
  Pkt f(kChannelSensor, 0);
  f.timebase(10).report(kReportGyroscope, static_cast<std::uint8_t>(next_seq + 128), 3, 0, {0, 0, 0});
  bus.push(f.data(), f.size());
  run_until(drv, bus, 2 * kSec + 50 * kMs, &c);
  check_eq(drv.stats().seq_flips, 1, "sequence flip counted");
  check_eq(static_cast<long long>(drv.stats().report[kReportGyroscope].lost - lost_before), 0, "and not as a loss");

  // A real loss is counted: skip five.
  bus.start_seq[kReportGyroscope] = static_cast<std::uint8_t>(bus.start_seq[kReportGyroscope] + 5);
  run_until(drv, bus, 2 * kSec + 300 * kMs, &c);
  check_eq(static_cast<long long>(drv.stats().report[kReportGyroscope].lost - lost_before), 5, "five lost samples counted");
}

void test_driver_stall_restarts() {
  FakeBus bus;
  Config cfg;
  Bno08x<FakeBus> drv(bus, cfg);
  Counts c;
  run_until(drv, bus, kSec, &c);
  check_eq(static_cast<long long>(drv.state()), static_cast<long long>(State::kRunning), "running");
  bus.silent = true;  // alive, answers every read with "nothing", sends no data
  run_until(drv, bus, 1200 * kMs + kSec, &c);
  check(drv.stats().restarts >= 1, "a silent sensor is restarted", drv.stats().restarts, 1);
  bus.silent = false;
  run_until(drv, bus, 8 * kSec, &c);
  check_eq(static_cast<long long>(drv.state()), static_cast<long long>(State::kRunning), "running after the silence");
  check(bus.soft_resets >= 1, "it was soft-reset", bus.soft_resets, 1);
}

void test_driver_reset_first() {
  FakeBus bus;
  Config cfg;
  cfg.reset_first = true;
  Bno08x<FakeBus> drv(bus, cfg);
  Counts c;
  run_until(drv, bus, 2 * kSec, &c);
  check_eq(static_cast<long long>(drv.state()), static_cast<long long>(State::kRunning), "running after a reset first");
  check_eq(bus.soft_resets, 1, "one soft reset");
  check_eq(c.resets, 1, "reset complete seen");
}

// ---------------------------------------------------------------------------------------------
// Recovery on a simulated hub (sim_hub.hpp): rover-bot#43. The hub answers as the real one did in the
// captures; each case scripts one failure and checks what the reader does about it, in simulated time.

using sim::GapProbe;
using sim::SimHub;

bool all_flowing(const GapProbe& p, std::int64_t since) {
  return p.last_of[kReportGyroscope] >= since && p.last_of[kReportGameRotationVector] >= since &&
         p.last_of[kReportAccelerometer] >= since;
}

// The capture of 2026-12-07 as a script. The reader that soft-resets a hub that it could have waited for
// meets a hub that is then deaf for 6.4 s; the one that retries the failed write does not meet it.
void test_sim_replay_pivot_capture() {
  SimHub hub;
  sim::script_pivot_capture(hub);
  hub.now = 2 * kSec;
  Config cfg;
  Bno08x<SimHub> drv(hub, cfg);
  GapProbe p;
  p.from = 3 * kSec;
  sim::run(drv, hub, 13 * kSec, &p);
  std::printf("  replay of pivot-0.6-floor.raw: longest gyro gap %.3f s (from %.3f s), %llu re-enables, %llu soft resets, %llu write retries\n",
              static_cast<double>(p.max_gap) / 1e9, static_cast<double>(p.gap_after) / 1e9,
              static_cast<unsigned long long>(drv.stats().re_enables), static_cast<unsigned long long>(drv.stats().soft_resets),
              static_cast<unsigned long long>(drv.stats().write_retries));
  // The hub is down for its own restarts: 92 ms of NACKs, 65 ms to be ready, the Set Feature response 40 ms,
  // the first sample 10 ms; the write NACKs for another 36 ms. Nothing but that may cost time.
  check(p.max_gap < 450 * kMs, "pivot capture: the longest gyro gap is bounded by the hub's own restart", p.max_gap / kMs, 450);
  check_eq(hub.soft_resets, 0, "pivot capture: the reader never soft-resets a hub that is restarting");
  check(drv.stats().write_retries >= 1, "pivot capture: the failed write is retried", drv.stats().write_retries, 1);
  check(all_flowing(p, 12 * kSec), "pivot capture: all three reports flow at the end");
  check_eq(static_cast<long long>(drv.state()), static_cast<long long>(State::kRunning), "pivot capture: running");
}

// The same hub, but one that the reader does soft-reset (the old reader's path: it is forced here by a
// hub that is deaf from 3.87 to 10.28 s whatever is written): the reader keeps cycling at the pace of
// its deadlines and finds the hub when it restarts, at most one cycle later.
void test_sim_deaf_hub_cycles_and_recovers() {
  SimHub hub;
  hub.deaf_from = 3 * kSec;
  hub.deaf_to = 10 * kSec;
  hub.now = 2 * kSec;
  Config cfg;
  Bno08x<SimHub> drv(hub, cfg);
  GapProbe p;
  p.from = 2500 * kMs;
  sim::run(drv, hub, 14 * kSec, &p);
  check(all_flowing(p, 13 * kSec), "deaf hub: all reports flow once it restarts");
  // From the hub's watchdog restart to the first sample: its NACKs, start-up and the enables.
  check(p.max_gap < 7 * kSec + 500 * kMs, "deaf hub: the gap is the hub's deafness plus its restart", p.max_gap / kMs, 7500);
  check(drv.stats().soft_resets >= 5, "deaf hub: the reader keeps trying soft resets", drv.stats().soft_resets, 5);
  check(drv.stats().soft_resets <= 14, "deaf hub: and not in a spin", drv.stats().soft_resets, 14);
}

// How long a hub that comes back (listening again, nothing enabled, no restart of its own) takes to deliver
// again, at every phase of the reader's cycle. This is the worst case the design gives when the bus works.
void test_sim_worst_case_recovery() {
  std::int64_t worst = 0;
  std::int64_t worst_heal = 0;
  for (std::int64_t heal = 5000 * kMs; heal < 6300 * kMs; heal += 20 * kMs) {
    SimHub hub2;
    hub2.deaf_from = 3 * kSec;
    hub2.deaf_to = heal;
    hub2.deaf_heals_quietly = true;
    hub2.now = 2 * kSec;
    Config cfg;
    Bno08x<SimHub> drv2(hub2, cfg);
    GapProbe q;
    sim::run(drv2, hub2, heal, &q);
    // Continue the same driver and record only what arrives after the heal.
    std::int64_t firsts[3] = {0, 0, 0};
    std::int64_t first_all = 0;  // when the last of the three came back
    while (hub2.now < heal + 4 * kSec) {
      const std::int64_t next = drv2.step([&](const Event& e, std::int64_t packet_ns) {
        if (e.kind != EventKind::kSample) return;
        const int k = e.sample.report_id == kReportGyroscope ? 0 : e.sample.report_id == kReportGameRotationVector ? 1 : e.sample.report_id == kReportAccelerometer ? 2 : -1;
        if (k >= 0 && firsts[k] == 0) firsts[k] = packet_ns;
      });
      hub2.now = next > hub2.now ? next : hub2.now + 1000000;
    }
    first_all = firsts[0];
    for (std::int64_t f : firsts) {
      if (f == 0) first_all = 1000 * kSec;
      if (f > first_all && first_all != 1000 * kSec) first_all = f;
    }
    const std::int64_t took = first_all - heal;
    if (took > worst) {
      worst = took;
      worst_heal = heal;
    }
  }
  std::printf("  worst recovery after a deaf hub listens again: %.3f s (it healed at %.3f s)\n", static_cast<double>(worst) / 1e9,
              static_cast<double>(worst_heal) / 1e9);
  check(worst < 1500 * kMs, "worst case: every report delivers within 1.5 s of the hub listening again", worst / kMs, 1500);
}

void test_sim_lost_set_feature() {
  SimHub hub;
  hub.drop_sets = 1;  // the game rotation vector's Set Feature never arrives
  Config cfg;
  Bno08x<SimHub> drv(hub, cfg);
  GapProbe p;
  sim::run(drv, hub, kSec, &p);
  check_eq(static_cast<long long>(drv.state()), static_cast<long long>(State::kRunning), "lost Set Feature: running");
  check(drv.stats().re_enables >= 1, "lost Set Feature: sent again", drv.stats().re_enables, 1);
  check_eq(hub.soft_resets_sent, 0, "lost Set Feature: no soft reset for it");
  check_eq(drv.stats().attempts, 1, "lost Set Feature: no new attempt");
  check(p.first[kReportGameRotationVector] != 0 && p.first[kReportGameRotationVector] < 260 * kMs,
        "lost Set Feature: the report delivers within 260 ms", p.first[kReportGameRotationVector] / kMs, 260);

  // Lost in running: the report stops (a hub that dropped one feature), sent again by the sample deadline.
  SimHub h2;
  Bno08x<SimHub> d2(h2, cfg);
  GapProbe q;
  sim::run(d2, h2, kSec, &q);
  h2.drop_sets = 0;
  const std::uint64_t before = d2.stats().re_enables;
  h2.silent_from = kSec;
  h2.silent_to = kSec + 100 * kMs;  // 100 ms with no reports: under the deadline (150 ms + 5 intervals): nothing to do
  sim::run(d2, h2, 2 * kSec, &q);
  check_eq(d2.stats().re_enables, before, "a 100 ms pause is no reason to re-enable");
}

void test_sim_corrupt_feature_response() {
  SimHub hub;
  hub.bogus_sets = 1;  // lost on the wire, and the answer read back says 4294922000 us
  Config cfg;
  Bno08x<SimHub> drv(hub, cfg);
  GapProbe p;
  sim::run(drv, hub, kSec, &p);
  check_eq(drv.stats().bad_feature_responses, 1, "corrupt response: counted");
  check_eq(static_cast<long long>(drv.state()), static_cast<long long>(State::kRunning), "corrupt response: running");
  check(drv.stats().re_enables >= 1, "corrupt response: not taken as enabled, sent again", drv.stats().re_enables, 1);
  check(p.first[kReportGameRotationVector] != 0 && p.first[kReportGameRotationVector] < 260 * kMs,
        "corrupt response: the report delivers within 260 ms", p.first[kReportGameRotationVector] / kMs, 260);

  // Obeyed, but the response is corrupt: samples show it is on; no needless re-enable.
  SimHub h2;
  h2.bogus_responses = 1;
  Bno08x<SimHub> d2(h2, cfg);
  GapProbe q;
  sim::run(d2, h2, kSec, &q);
  check_eq(d2.stats().bad_feature_responses, 1, "corrupt response of an enabled report: counted");
  check_eq(d2.stats().re_enables, 0, "and the samples that follow confirm it");
  check_eq(static_cast<long long>(d2.state()), static_cast<long long>(State::kRunning), "running");
}

void test_sim_write_failure_during_init() {
  SimHub hub;
  hub.write_nak_from[0] = 3 * kMs;
  hub.write_nak_to[0] = 90 * kMs;  // the Product ID or the Set Features hit it: 20 ms of retries each, several rounds
  hub.n_write_nak = 1;
  Config cfg;
  Bno08x<SimHub> drv(hub, cfg);
  GapProbe p;
  sim::run(drv, hub, kSec, &p);
  check_eq(static_cast<long long>(drv.state()), static_cast<long long>(State::kRunning), "write failure in init: running");
  check(drv.stats().write_retries >= 1, "write failure in init: retried", drv.stats().write_retries, 1);
  check_eq(drv.stats().attempts, 1, "write failure in init: one attempt");
  check_eq(hub.soft_resets_sent, 0, "write failure in init: no soft reset");
  check(all_flowing(p, 900 * kMs), "write failure in init: all reports flow");

  // A write that never works (a hub that answers reads and NACKs every write): the attempt is abandoned
  // after max_write_tries, not retried for ever.
  SimHub h2;
  h2.write_nak_from[0] = 0;
  h2.write_nak_to[0] = 3 * kSec;
  h2.n_write_nak = 1;
  Bno08x<SimHub> d2(h2, cfg);
  GapProbe q;
  sim::run(d2, h2, 2 * kSec, &q);
  check(d2.stats().restarts >= 1, "a write that never works ends the attempt", d2.stats().restarts, 1);
  sim::run(d2, h2, 6 * kSec, &q);
  check_eq(static_cast<long long>(d2.state()), static_cast<long long>(State::kRunning), "and the reader runs once writes work");
}

void test_sim_restart_in_the_middle_of_init() {
  SimHub hub;
  hub.reboot_at[0] = 20 * kMs;  // after the Set Features went out, before their responses
  hub.n_reboot_at = 1;
  Config cfg;
  Bno08x<SimHub> drv(hub, cfg);
  GapProbe p;
  sim::run(drv, hub, kSec, &p);
  check_eq(static_cast<long long>(drv.state()), static_cast<long long>(State::kRunning), "restart in init: running");
  check_eq(drv.stats().unsolicited_resets, 1, "restart in init: noticed");
  check_eq(hub.soft_resets_sent, 0, "restart in init: no soft reset on top of the hub's");
  check_eq(drv.stats().restarts, 0, "restart in init: no failure, no backoff");
  check(all_flowing(p, 900 * kMs), "restart in init: all reports flow");
  check(p.first[kReportGyroscope] < 450 * kMs, "restart in init: first gyro sample within 450 ms", p.first[kReportGyroscope] / kMs, 450);
}

void test_sim_repeated_restarts_300ms_apart() {
  SimHub hub;
  for (int k = 0; k < 8; ++k) hub.reboot_at[k] = (1000 + 300 * k) * kMs;
  hub.n_reboot_at = 8;
  const std::int64_t last = 3100 * kMs;  // the eighth restart
  hub.now = 0;
  Config cfg;
  Bno08x<SimHub> drv(hub, cfg);
  GapProbe p;
  sim::run(drv, hub, last + 3 * kSec, &p);
  check_eq(static_cast<long long>(drv.state()), static_cast<long long>(State::kRunning), "restarts 300 ms apart: running");
  check(all_flowing(p, last + 2 * kSec), "restarts 300 ms apart: all reports flow after the last");
  check_eq(hub.soft_resets_sent, 0, "restarts 300 ms apart: the reader never adds a soft reset");
  check(drv.stats().unsolicited_resets >= 6, "restarts 300 ms apart: noticed", drv.stats().unsolicited_resets, 6);
  // After the last restart the hub is back within: NACKs 92 + start-up 65 + response 40 + first sample 10, with the reader's polls.
  GapProbe after;
  SimHub h2;
  for (int k = 0; k < 8; ++k) h2.reboot_at[k] = (1000 + 300 * k) * kMs;
  h2.n_reboot_at = 8;
  Bno08x<SimHub> d2(h2, cfg);
  sim::run(d2, h2, last, &after);
  GapProbe tail;
  sim::run(d2, h2, last + 3 * kSec, &tail);
  check(tail.first[kReportGyroscope] != 0 && tail.first[kReportGyroscope] - last < 450 * kMs,
        "restarts 300 ms apart: the gyro is back within 450 ms of the last restart", (tail.first[kReportGyroscope] - last) / kMs, 450);
}

// A hub that is already restarting when the reader's soft reset falls due is not reset again.
void test_sim_reset_does_not_fight_a_restart() {
  SimHub hub;
  hub.silent_from = 1000 * kMs;  // silent: enabled, answering reads, sending nothing
  hub.silent_to = 1550 * kMs;     // ends with its restart
  hub.reboot_at[0] = 1550 * kMs;  // its own restart, while the reader is in its backoff after the stall
  hub.n_reboot_at = 1;
  Config cfg;
  Bno08x<SimHub> drv(hub, cfg);
  GapProbe p;
  sim::run(drv, hub, 3 * kSec, &p);
  check_eq(drv.stats().unsolicited_resets, 1, "reset vs restart: the hub's restart is noticed");
  check_eq(hub.soft_resets_sent, 0, "reset vs restart: no soft reset was sent into it");
  check_eq(drv.stats().deferred_resets, 1, "reset vs restart: the due soft reset was held back");
  check(all_flowing(p, 2500 * kMs), "reset vs restart: all reports flow again");
}

void test_sim_quiet_hub_is_reset_at_once() {
  SimHub hub;
  hub.silent_from = 1000 * kMs;
  hub.silent_to = 1700 * kMs;  // alive and quiet, no restart: the reset is sent without waiting for long
  Config cfg;
  Bno08x<SimHub> drv(hub, cfg);
  GapProbe p;
  p.from = 500 * kMs;
  sim::run(drv, hub, 4 * kSec, &p);
  check(all_flowing(p, 3500 * kMs), "quiet hub: reports flow again");
  check(p.max_gap < 1200 * kMs, "quiet hub: the gap is its silence plus a recovery of about a second", p.max_gap / kMs, 1200);
}

// A bus whose clock line is held low (rover-bot#240): the kernel gives up on each transfer after 0.8 s (eight clock-stretch timeouts of
// 100 ms on the software bus). It writes with LinuxI2c's own retry rule.
struct HeldBus {
  std::int64_t now = 0;
  int transfers = 0;
  bool transfer() {
    now += 800 * kMs;
    ++transfers;
    return false;
  }
  std::int64_t now_ns() { return now; }
  ReadResult read_packet(std::uint8_t*, std::size_t) {
    transfer();
    ReadResult r;
    r.time_ns = now;
    r.status = IoStatus::kError;
    return r;
  }
  bool write_packet(const std::uint8_t*, std::size_t) {
    return write_with_retries([&] { return transfer(); }, [&] { return now; }, [&] { now += kMs; });
  }
};

void test_held_bus() {
  HeldBus bus;
  check(!bus.write_packet(nullptr, 0) && bus.transfers == 1, "held bus: a packet is tried once, not twenty times", bus.transfers, 1);
  Config cfg;
  Bno08x<HeldBus> drv(bus, cfg);
  const auto none = [](const Event&, std::int64_t) {};
  std::int64_t longest = 0;
  while (bus.now < 60 * kSec) {
    const std::int64_t t0 = bus.now;
    const std::int64_t next = drv.step(none);
    longest = std::max(longest, bus.now - t0);
    if (next > bus.now) bus.now = next;
  }
  check(longest <= 1700 * kMs, "held bus: no step of the driver over two transfers (a stop waits 4 s for it)", longest / kMs, 1700);
  const std::int64_t t0 = bus.now;
  check(!drv.shutdown(), "held bus: the shutdown says the reports were not switched off");
  check(bus.now - t0 <= 900 * kMs, "held bus: and gives up after one transfer", (bus.now - t0) / kMs, 900);

  // A hub that is only busy NACKs at once: it still gets its twenty tries, and one that comes back in time is written.
  std::int64_t now = 0;
  int tries = 0;
  const auto clock = [&] { return now; };
  const auto pause = [&] { now += kMs; };
  bool written = write_with_retries([&] { now += 300000; ++tries; return false; }, clock, pause);
  check(!written && tries == 20, "busy hub: twenty tries", tries, 20);
  tries = 0;
  written = write_with_retries([&] { now += 300000; ++tries; return tries == 15; }, clock, pause);
  check(written && tries == 15, "busy hub: written once it answers", tries, 15);
}

// ---------------------------------------------------------------------------------------------
// The restart log of imu_dump (restart_log.hpp, rover-bot#143)

// What the tool's LoggedBus does, over the simulated hub: every packet to the log and to a raw file held in memory.
struct RecordingHub {
  sim::SimHub& hub;
  RestartLog log;
  std::vector<std::uint8_t> raw;
  explicit RecordingHub(sim::SimHub& h) : hub(h), raw(kRawMagic, kRawMagic + sizeof kRawMagic) {}
  std::int64_t now_ns() { return hub.now; }
  ReadResult read_packet(std::uint8_t* buf, std::size_t cap) {
    const ReadResult r = hub.read_packet(buf, cap);
    if (r.status == IoStatus::kOk) {
      log.packet(r.time_ns, 0, buf, r.length);
      record(r.time_ns, 0, buf, r.length);
    } else if (r.status == IoStatus::kError) {
      const std::uint8_t e = 5;
      record(hub.now, 2, &e, 1);
    }
    return r;
  }
  bool write_packet(const std::uint8_t* pkt, std::size_t len) {
    const bool ok = hub.write_packet(pkt, len);
    if (ok) {
      log.packet(hub.now, 1, pkt, len);
      record(hub.now, 1, pkt, len);
    }
    return ok;
  }
  void record(std::int64_t t, std::uint8_t direction, const std::uint8_t* pkt, std::size_t len) {
    std::uint8_t rec[kRawRecordHeader + kMaxPacket];
    raw.insert(raw.end(), rec, rec + encode_raw_record(rec, sizeof rec, t, direction, pkt, len));
  }
};

template <class F>
std::string printed(F&& f) {
  std::FILE* t = std::tmpfile();
  if (t == nullptr) return "no temporary file";
  f(t);
  if (std::fseek(t, 0, SEEK_SET) != 0) return "seek failed";
  std::string s;
  int c = 0;
  while ((c = std::fgetc(t)) != EOF) s.push_back(static_cast<char>(c));
  std::fclose(t);
  return s;
}

bool has(const std::string& s, const char* what) {
  if (s.find(what) != std::string::npos) return true;
  std::fprintf(stderr, "not found: \"%s\" in:\n%s", what, s.c_str());
  return false;
}

// Four restarts of the hub's own, one of each kind the bench has to tell apart and one with a value no document has.
void test_restart_causes_live_and_from_the_file() {
  sim::SimHub hub;
  hub.reboot_at[0] = 2 * kSec;
  hub.reboot_cause[0] = 1;
  hub.reboot_at[1] = 4 * kSec;
  hub.reboot_cause[1] = 2;
  hub.reboot_at[2] = 6 * kSec;
  hub.reboot_cause[2] = 3;
  hub.reboot_at[3] = 8 * kSec;
  hub.reboot_cause[3] = 0x81;  // a power on with bit 7 flipped, as the bus did on 2026-12-06
  hub.n_reboot_at = 4;
  RecordingHub bus(hub);
  Bno08x<RecordingHub> drv(bus, Config{});
  sim::GapProbe probe;
  sim::run(drv, hub, 10 * kSec, &probe);
  const RestartLog& log = bus.log;
  check_eq(log.unsolicited(), 4, "restart log: four restarts by itself");
  check_eq(drv.stats().unsolicited_resets, 4, "restart log: the reader counts the same");
  check_eq(log.ours(), 0, "restart log: none of ours");
  check(log.by_cause(false, 1) == 1 && log.by_cause(false, 2) == 1 && log.by_cause(false, 3) == 1 && log.by_cause(false, 6) == 1 && log.by_cause(false, 0) == 0,
        "restart log: one of each cause, the undocumented value apart");
  check(log.supply() == 1 && log.bus() == 2, "restart log: supply 1, bus 2");
  check_eq(log.kept(), 4, "restart log: all listed");
  for (std::size_t i = 0; i < log.kept(); ++i) {
    const std::int64_t late = log.restart(i).t_ns - hub.reboot_at[i];
    check(late > 0 && late < 250 * kMs, "restart log: the time is that of the restart", late / kMs, 160);
  }
  const std::string live = printed([&](std::FILE* f) { log.print(f, 0); });
  check(has(live, "restart 1 at 2.") && has(live, "cause 1 (power on)") && has(live, "cause 3 (watchdog)") && has(live, "cause 129 (not a documented cause"),
        "restart log: the printed lines");
  const std::string file = printed([&](std::FILE* f) { check(print_raw_report(f, bus.raw.data(), bus.raw.size()), "restart log: the raw file is read"); });
  check(has(file, "by itself 4: power on (1) 1, internal reset (2) 1, watchdog (3) 1") && has(file, "supply (cause 1): 1; at the bus (cause 3, or 2 by itself): 2"),
        "restart log: the raw file gives the same counts");
  char want[80];
  std::snprintf(want, sizeof want, "read errors %llu (limit 0), unsolicited resets 4", static_cast<unsigned long long>(drv.stats().read_errors));
  check(has(file, want), "restart log: the raw file gives the reader's read errors");
  std::snprintf(want, sizeof want, "longest gyro gap %.1f ms", static_cast<double>(drv.stats().report[kReportGyroscope].max_arrival_gap_ns) / 1e6);
  check(has(file, want), "restart log: the raw file gives the reader's gyro gap");
  // A file cut in the middle of a record is reported up to there.
  const std::string cut = printed([&](std::FILE* f) { check(print_raw_report(f, bus.raw.data(), bus.raw.size() - 3), "restart log: a cut file is read"); });
  check(has(cut, "cut short") && has(cut, "by itself 4"), "restart log: a cut file says so");
  check(!print_raw_report(stderr, reinterpret_cast<const std::uint8_t*>(live.data()), live.size()), "restart log: another file is refused");
  std::fputs(file.c_str(), stdout);  // the sample a reader of the test log sees
}

// The hub of 2026-12-07 (script_pivot_capture): deaf after our soft reset, it restarts later by its watchdog. That cause is the hub's.
void test_restart_after_an_ignored_soft_reset() {
  sim::SimHub hub;
  hub.deaf_from = 2 * kSec;
  hub.deaf_to = 6 * kSec;
  RecordingHub bus(hub);
  Bno08x<RecordingHub> drv(bus, Config{});
  sim::GapProbe probe;
  sim::run(drv, hub, 8 * kSec, &probe);
  check(hub.soft_resets_sent > 0 && hub.soft_resets == 0, "ignored soft reset: sent, not done");
  check(bus.log.by_cause(true, 3) == 1 && bus.log.by_cause(true, 2) == 0, "ignored soft reset: the watchdog restart is seen as one", bus.log.by_cause(true, 3), 1);
  check_eq(bus.log.bus(), 1, "ignored soft reset: counted as the bus's");
}

void test_restart_log_edges() {
  static const std::uint8_t rc[5] = {5, 0x80, 1, 1, 1};
  static const std::uint8_t soft[5] = {5, 0, 1, 0, 1};
  static const std::uint8_t ask[6] = {6, 0, 2, 0, 0xF9, 0};
  std::uint8_t pid[20] = {0x14, 0x80, 2, 3, 0xF8, 1, 3, 2};
  RestartLog log;
  const std::size_t before = g_allocations;
  log.packet(1, 0, rc, sizeof rc);  // left in the hub's queue from before the run
  log.packet(2, 1, ask, sizeof ask);
  log.packet(3, 0, pid, sizeof pid);
  check(log.unsolicited() == 0 && log.cause_at_start() == 1, "edges: a restart from before the run is not the run's");
  log.packet(4, 0, rc, sizeof rc);
  log.packet(5, 0, rc, sizeof rc);  // again before the answer
  check(log.unsolicited() == 2 && log.by_cause(false, 0) == 2, "edges: neither cause read yet");
  pid[5] = 0;  // another component's entry
  log.packet(6, 0, pid, sizeof pid);
  check_eq(log.by_cause(false, 0), 2, "edges: a cause of 0 is no cause");
  pid[5] = 2;
  log.packet(7, 0, pid, sizeof pid);
  check(log.by_cause(false, 0) == 1 && log.by_cause(false, 2) == 1, "edges: the answer is the last restart's");
  log.packet(8, 1, soft, sizeof soft);
  log.packet(9, 0, rc, sizeof rc);
  log.packet(10, 0, pid, sizeof pid);
  check(log.ours() == 1 && log.by_cause(true, 2) == 1 && log.bus() == 1, "edges: our reset's cause 2 is not the bus's");
  for (int i = 0; i < 1000; ++i) {
    log.packet(20 + 2 * i, 0, rc, sizeof rc);
    log.packet(21 + 2 * i, 0, pid, sizeof pid);
  }
  check(log.kept() == RestartLog::kKept && log.unsolicited() == 1002 && log.by_cause(false, 2) == 1001, "edges: all counted, the first kept");
  check_eq(static_cast<long long>(g_allocations - before), 0, "edges: the log allocates nothing");
  check(has(printed([&](std::FILE* f) { log.print(f, 0); }), "and 939 more"), "edges: says how many are not listed");
}

// Real bytes (capture_fixture.hpp): a restart of the hub's own before the reader asked, and the two real answers.
void test_restart_log_real_capture() {
  const std::string s = printed([&](std::FILE* f) { check(print_raw_report(f, fixture::kCapture, sizeof fixture::kCapture), "real capture: read"); });
  check(has(s, "at the start the hub gave reset cause 2 (internal reset)") && has(s, "read errors 4 (limit 0)"), "real capture: the cause and the failed reads");
}

void test_pass_row() {
  PassRow r;
  r.seconds = 900;
  r.gyro_samples = 90000;
  r.gyro_gap_ns = 25 * kMs;
  const auto ok = [&] {
    bool v = false;
    printed([&](std::FILE* f) { v = print_pass_row(f, r); });
    return v;
  };
  check(ok(), "pass row: at the limit is within");
  r.gyro_gap_ns += 100000;
  check(!ok(), "pass row: a gap over 25 ms is outside");
  r.gyro_gap_ns = 0;
  r.read_errors = 1;
  check(!ok(), "pass row: a read error is outside");
  r.read_errors = 0;
  r.unsolicited = 1;
  check(!ok(), "pass row: a reset is outside");
  r.unsolicited = 0;
  r.gyro_samples = 0;
  check(!ok(), "pass row: no gyro sample is outside");
}

}  // namespace

int main() {
  test_held_bus();
  test_sim_replay_pivot_capture();
  test_sim_deaf_hub_cycles_and_recovers();
  test_sim_worst_case_recovery();
  test_sim_lost_set_feature();
  test_sim_corrupt_feature_response();
  test_sim_write_failure_during_init();
  test_sim_restart_in_the_middle_of_init();
  test_sim_repeated_restarts_300ms_apart();
  test_sim_reset_does_not_fight_a_restart();
  test_sim_quiet_hub_is_reset_at_once();
  test_header();
  test_encode();
  test_q_points();
  test_status_and_delay();
  test_several_reports_and_edges();
  test_real_capture();
  test_real_first_samples();
  test_plausible();
  test_raw_format();
  test_driver_bringup();
  test_poll_period_cost();
  test_driver_hub_restarts_by_itself();
  test_driver_dead_sensor_backs_off();
  test_driver_recovers_after_outage();
  test_driver_corruption();
  test_driver_stall_restarts();
  test_driver_reset_first();
  test_restart_causes_live_and_from_the_file();
  test_restart_after_an_ignored_soft_reset();
  test_restart_log_edges();
  test_restart_log_real_capture();
  test_pass_row();
  if (failures != 0) {
    std::fprintf(stderr, "test_bno08x: %d failures\n", failures);
    return 1;
  }
  std::puts("test_bno08x: ok");
  return 0;
}
