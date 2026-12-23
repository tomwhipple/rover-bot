// pi/imu/bno08x.hpp: a reader for the BNO085 (BNO08x) IMU on its own I2C bus (a software bus, /dev/i2c-3; it was the Pi's bus 1 until 2026-12-07), header-only C++17,
// standard library and POSIX/Linux i2c-dev only. Two layers:
//
//   1. Pure parser and encoder, no I/O (parse_packet, encode_*): SHTP packet framing, the commands
//      the reader sends (Set Feature, Product ID request) and the input reports it decodes (game
//      rotation vector, calibrated gyroscope, accelerometer, gravity), each with its status, sequence
//      number, delay and the timebase reference of its packet. Nothing allocates.
//   2. A Linux I2C transport (LinuxI2c) and a driver (Bno08x<Bus>, a state machine over any bus that
//      has LinuxI2c's three methods, so the tests run it on a fake) that brings the sensor up,
//      polls it, stamps every sample on the boot clock and recovers when the sensor stops answering.
//
// WHERE THE FACTS COME FROM. The comments mark them: "[device]" was observed on this rover's board
// (2026-12-06, firmware 3.2.13; evidence in the PR and in the captures under
// /home/claw/rover-data/imu/2026-12-06/), "[doc]" comes from the SH-2 Reference Manual (CEVA, 1000-3625),
// the SHTP Reference Manual (1000-3535) or the BNO080/BNO085 datasheet (1000-3927) and was NOT checked
// on the device, "[bench]" comes from the biped's bench notes (experiments/plan-b-bench in the
// biped repo). Nothing was downloaded: no CEVA driver, no Arduino library.
//
// THE BOARD. A GY-BNO08X breakout, address 0x4B, wired VCC/GND/SCL/SDA only: no INT pin (so the
// reader polls) and no RST pin (so the only reset it has is the soft one over SHTP's executable
// channel; see "Recovery"). The bus is shared with the board's DS3231 clock at 0x68, which the kernel
// owns: this code never selects 0x68, and every transaction it starts is a plain read() or write() of
// one SHTP packet on a file descriptor addressed to 0x4B, which the kernel completes or fails in
// bounded time; there is no bit-banging and no way for this code to leave the bus half-driven.
//
// SHTP OVER I2C (what the device does).
//   * A packet is a 4-byte header (length LSB, length MSB with bit 15 the "continuation" bit,
//     channel, sequence) and a payload; the length counts the header [doc, device].
//   * The host reads the header (4 bytes), learns the length, and reads the whole packet again from
//     its start, header included [doc, device]. A header-only read does NOT consume the packet: the
//     same header comes again, with the sequence byte advanced [device]. A read longer than the
//     packet returns it followed by zero bytes [device].
//   * Nothing pending: the header reads back as length 0 [device]; 0xFFFF (length 0x7FFF) is also
//     treated as nothing, as a floating or unpowered bus reads that way [doc].
//   * The continuation bit and the sequence byte of the header of the second (full) read differ from
//     the first (header) read of the same packet: the full read carries bit 15 set and a sequence
//     one higher than the header read [device]. So neither is a property of the packet. The SHTP
//     sequence therefore counts reads, not packets, and is NOT used here to find lost data; the
//     report's own 8-bit sequence number is (per report id).
//   * The sensor hub batches: after 100 ms without a read, one packet of 189 bytes was waiting
//     [device]. The advertisement (channel 0) says the maximum read cargo is 0x7FFF; packets seen
//     were at most 276 bytes (the advertisement itself). kMaxPacket is the buffer size: a longer
//     packet is an error that ends in a re-initialisation, never a truncation.
//   * Channels: 0 command (the advertisement), 1 executable (soft reset), 2 control (Product ID,
//     Set Feature and its response), 3 normal sensor reports, 4 wake sensor reports, 5 gyro rotation
//     vector. [doc; 0..3 seen on the device]. The reports used here arrive on channel 3 [device].
//
// BUS CORRUPTION [device]. At the Pi's 100 kHz this sensor and the Pi's I2C controller do not get
// along (the BCM2835's clock-stretching defect is the likely cause; the BNO08x stretches the clock
// on most reads). Measured with this code on this rover:
//   * about one report in a hundred carries a flipped bit 7 in one byte (0xFB read as 0x7B, 0xFF as
//     0x7F, 0x3F as 0xBF), and now and then a packet is read as all ones or shifted by a bit;
//   * about every 3 to 7 seconds of streaming the sensor stops answering (every read NACKed, EIO)
//     for about 90 ms and restarts itself (the advertisement and "reset complete" come, reset cause
//     2, internal), losing its enabled reports and its heading reference. It happens at any rate
//     from 20 to 100 Hz and any poll period from 2 to 30 ms, with one report or three, and never
//     while the host did not read (8 s of silence after enabling: no reset).
// The reader therefore validates before it delivers (framing, known report ids, plausible()),
// drops what fails and counts it, and re-enables the reports by itself after a restart. It cannot
// make the corruption go away. The measured numbers and the proposed cure (a 400 kHz bus, which
// is the usual advice for this part on a Pi, or a software I2C bus, or the UART-RVC mode) are in
// the PR; none was tried on the device, as the bus configuration is not this code's to change.
//
// TIME. A sensor channel packet starts with a Base Timestamp Reference (0xFB): a 32-bit time in
// 100 us ticks, which [doc] is the time between the sample time reference and the moment the hub
// asked for the host's attention (INT). A report's delay field (14 bits, 100 us ticks) is the time
// after that reference at which the sample was taken. The sample's time on the host's clock is
//     t_sample = t_INT - base + delay.
// With no INT pin the host does not see t_INT. It stamps the packet when its header read returns
// non-empty (packet_ns), which is later than t_INT by the unknown time the packet waited for the
// poll (0 to one poll period, plus the bus time of the header read). So t_sample is late by that
// wait: on average half a poll period. The sample times are therefore uniform to within the poll
// period, and a consumer that wants better regresses them against the sequence numbers.
//
// POLL PERIOD. Default 4 ms; roverslam's slam_imu_poll_ms sets it, and never above the report interval
// (10 ms at 100 Hz). 10 ms was tried on the rover on 2026-12-07 to save CPU: it did not save much (530
// bus transactions a second and 58 % of a core in roverslam, against 757 and 68 % at 4 ms) and the hub
// reset itself at motor starts in that run; a later run at 4 ms had a reset too, so the poll period is
// not shown to be the cause, and 4 ms stays the default as the setting with more clean runs
// (docs/2026-12-07-imu-own-bus.md). It was 4 ms while the bus was the hardware one, where an empty poll
// cost a 4-byte read, 0.4 ms on the wire at 100 kHz, and the stamp was late by 2 ms on average. Measured
// on the device at 100 Hz, 20 s each (2, 4, 8, 16 ms), the delivered rates and the bus load were the
// same within the run-to-run noise: the hub's own resets, not the poll period, set the loss.
// On the software bus (i2c-gpio, #43) every wire bit is a busy-wait in the kernel, and the hub batches
// what accrued between two visits into one packet, so a visit costs the same whether it carries 4 ms of
// samples or 10: at 10 ms the visits fall from 252 to 100 per second, three transactions each (header,
// packet, the drain's empty header): about 300 to 350 transactions per second against 757, and about a
// third fewer wire bits (the samples' own bytes are the rest); no sample is lost
// (test_poll_period_cost), only the stamp is late by 5 ms on average instead of 2 (the consumer regresses
// stamps against sequence numbers, as above). A visit is still drained to the empty header read, so a hub that
// holds several packets is emptied in one visit; the hub keeps at least 100 ms of reports.
// A single read of header and cargo (a guessed length on the first transaction) was not done: what the
// hub does with a read longer than its packet is not documented here and was not tried on the device.
//
// RECOVERY (see Bno08x below). Everything the driver does after a failure goes through the same
// path: stop talking, back off (100 ms doubling to 5 s, with no bus traffic while it waits), then
// start again, the second and later attempts with a soft reset (executable channel, command 1).
// What it cannot recover from without the RST pin: a sensor that holds SDA or SCL low (the kernel's
// transfer fails for every address on the bus, on the software bus after 0.8 s of busy-waiting: the
// only cure is to power the sensor off, or to clock SCL by hand, which this code will not do on a
// bus the kernel's RTC driver uses); a sensor whose firmware has hung so that it no longer answers
// even the soft reset (the driver goes on retrying every 5 s and says so in its state and counters,
// it never gives up and never busy-waits); and a sensor whose power browned out and came back in a
// state that does not match the soft-reset path.
#ifndef ROVER_IMU_BNO08X_HPP
#define ROVER_IMU_BNO08X_HPP

#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <initializer_list>

#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

#if defined(__has_include)
#if __has_include(<linux/i2c-dev.h>)
#include <linux/i2c-dev.h>
#endif
#endif
#ifndef I2C_SLAVE
#define I2C_SLAVE 0x0703
#endif

namespace rover {
namespace bno08x {

// ---------------------------------------------------------------------------------------------
// Constants

constexpr std::size_t kHeaderSize = 4;
// The buffer for one packet. The largest seen was 276 bytes [device]; a hub that had batched for a
// second would not reach this (the FIFO is far smaller [doc]). A longer one is an error.
constexpr std::size_t kMaxPacket = 2048;

constexpr std::uint8_t kChannelCommand = 0;
constexpr std::uint8_t kChannelExecutable = 1;
constexpr std::uint8_t kChannelControl = 2;
constexpr std::uint8_t kChannelSensor = 3;

constexpr std::uint8_t kReportAccelerometer = 0x01;  // Q8, m/s^2, gravity included
constexpr std::uint8_t kReportGyroscope = 0x02;      // Q9, rad/s, calibrated
constexpr std::uint8_t kReportMagnetometer = 0x03;   // Q4, uT (skipped by length, never decoded)
constexpr std::uint8_t kReportLinearAcceleration = 0x04;  // Q8, m/s^2
constexpr std::uint8_t kReportRotationVector = 0x05;      // Q14 quaternion, accuracy estimate Q12 rad
constexpr std::uint8_t kReportGravity = 0x06;             // Q8, m/s^2
constexpr std::uint8_t kReportGameRotationVector = 0x08;  // Q14 quaternion, no magnetometer
constexpr std::uint8_t kReportCommandResponse = 0xF1;
constexpr std::uint8_t kReportProductIdResponse = 0xF8;
constexpr std::uint8_t kReportProductIdRequest = 0xF9;
constexpr std::uint8_t kReportRebase = 0xFA;
constexpr std::uint8_t kReportTimebase = 0xFB;
constexpr std::uint8_t kReportGetFeatureResponse = 0xFC;
constexpr std::uint8_t kReportSetFeature = 0xFD;

constexpr std::size_t kSetFeatureSize = 17;
constexpr std::size_t kProductIdRequestSize = 2;
constexpr std::size_t kProductIdResponseSize = 16;
constexpr std::size_t kMaxReportId = 0x30;  // sample statistics are indexed by report id below this

// Length in bytes of a report on a sensor channel (its id byte included), 0 when the id is not in
// the table. The table is what lets a packet with a report the reader does not decode be walked
// to the end: a report has no length field, so an id missing here ends the packet. [doc]: sizes of
// the reports the hub can send, from the SH-2 Reference Manual's report descriptions; 0x01, 0x02,
// 0x06, 0x08 and the 0xFB timebase and the control replies were checked on the device.
inline std::size_t report_length(std::uint8_t id) {
  switch (id) {
    case kReportAccelerometer:
    case kReportGyroscope:
    case kReportMagnetometer:
    case kReportLinearAcceleration:
    case kReportGravity:
      return 10;
    case kReportGameRotationVector:
    case 0x29:  // AR/VR game rotation vector
      return 12;
    case kReportRotationVector:
    case 0x09:  // geomagnetic rotation vector
    case 0x28:  // AR/VR rotation vector
    case 0x2A:  // gyro-integrated rotation vector
      return 14;
    case 0x07:  // uncalibrated gyroscope
    case 0x0F:  // uncalibrated magnetometer
      return 16;
    case kReportTimebase:
    case kReportRebase:
      return 5;
    default:
      return 0;
  }
}

// ---------------------------------------------------------------------------------------------
// Packet framing

struct Header {
  std::uint16_t length = 0;  // bytes, header included, bit 15 cleared
  bool continuation = false;
  std::uint8_t channel = 0;
  std::uint8_t sequence = 0;
};

// Reads a header from the first four bytes. False when fewer than four are given.
inline bool parse_header(const std::uint8_t* p, std::size_t n, Header* h) {
  if (p == nullptr || h == nullptr || n < kHeaderSize) return false;
  const unsigned raw = static_cast<unsigned>(p[0]) | (static_cast<unsigned>(p[1]) << 8);
  h->length = static_cast<std::uint16_t>(raw & 0x7FFFu);
  h->continuation = (raw & 0x8000u) != 0;
  h->channel = p[2];
  h->sequence = p[3];
  return true;
}

// "Nothing yet": length 0 (what an idle hub answers [device]) or all ones (a floating bus [doc]).
inline bool header_says_nothing(const Header& h) { return h.length == 0 || h.length == 0x7FFF; }

// Writes a packet (header and payload) into out. Returns its size, or 0 when it does not fit in
// out or its length does not fit the 15-bit field. The continuation bit is never set: the reader
// sends only small commands.
inline std::size_t encode_packet(std::uint8_t* out, std::size_t cap, std::uint8_t channel,
                                 std::uint8_t sequence, const std::uint8_t* payload,
                                 std::size_t n) {
  const std::size_t total = kHeaderSize + n;
  if (out == nullptr || total > cap || total > 0x7FFF || (n > 0 && payload == nullptr)) return 0;
  out[0] = static_cast<std::uint8_t>(total & 0xFFu);
  out[1] = static_cast<std::uint8_t>((total >> 8) & 0x7Fu);
  out[2] = channel;
  out[3] = sequence;
  if (n > 0) std::memcpy(out + kHeaderSize, payload, n);
  return total;
}

inline void put_u16(std::uint8_t* p, std::uint16_t v) {
  p[0] = static_cast<std::uint8_t>(v & 0xFFu);
  p[1] = static_cast<std::uint8_t>(v >> 8);
}

inline void put_u32(std::uint8_t* p, std::uint32_t v) {
  for (unsigned k = 0; k < 4; ++k) p[k] = static_cast<std::uint8_t>((v >> (8 * k)) & 0xFFu);
}

inline std::uint16_t get_u16(const std::uint8_t* p) {
  return static_cast<std::uint16_t>(p[0] | (p[1] << 8));
}

inline std::uint32_t get_u32(const std::uint8_t* p) {
  return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) |
         (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
}

// The Set Feature command (report 0xFD) payload, kSetFeatureSize bytes: report id to configure, flags,
// change sensitivity, report interval (us; 0 turns the report off), batch interval (us; 0: report
// each sample as it is ready), sensor-specific configuration. Sent on the control channel [doc,
// device: the three reports started with these bytes and nothing else].
inline void encode_set_feature(std::uint8_t* out, std::uint8_t report_id, std::uint32_t interval_us,
                               std::uint32_t batch_us = 0, std::uint8_t flags = 0,
                               std::uint16_t sensitivity = 0, std::uint32_t specific = 0) {
  out[0] = kReportSetFeature;
  out[1] = report_id;
  out[2] = flags;
  put_u16(out + 3, sensitivity);
  put_u32(out + 5, interval_us);
  put_u32(out + 9, batch_us);
  put_u32(out + 13, specific);
}

// The Product ID request (report 0xF9) payload, kProductIdRequestSize bytes; the hub answers with
// one or more 0xF8 reports on the control channel [device: four of them came back, in two packets].
inline void encode_product_id_request(std::uint8_t* out) {
  out[0] = kReportProductIdRequest;
  out[1] = 0;
}

// ---------------------------------------------------------------------------------------------
// Decoded reports

// One sensor report. v holds the values in SI units: m/s^2 for the accelerometer, gravity and
// linear acceleration, rad/s for the gyroscope, and the quaternion (i, j, k, real) for the rotation
// vectors (count 4). raw holds the integers they were scaled from.
struct Sample {
  std::uint8_t report_id = 0;
  std::uint8_t accuracy = 0;       // status bits 1:0: 0 unreliable, 1 low, 2 medium, 3 high [doc]
  std::uint8_t sequence = 0;       // the report's own 8-bit counter, per report id [device]
  std::uint16_t delay_ticks = 0;   // status bits 7:2 as the high part, the delay byte as the low; 100 us
  std::uint32_t base_ticks = 0;    // the packet's Base Timestamp Reference, 100 us; 0 if it had none
  bool has_base = false;
  std::uint8_t count = 0;          // values used in v and raw
  std::int16_t raw[4] = {0, 0, 0, 0};
  double v[4] = {0, 0, 0, 0};
  double accuracy_estimate = 0;    // rad, rotation vector (0x05) only; 0 otherwise
};

// The host-clock time of a sample, given the time its packet was stamped: see TIME at the top.
inline std::int64_t sample_time_ns(std::int64_t packet_ns, const Sample& s) {
  return packet_ns - static_cast<std::int64_t>(s.base_ticks) * 100000 +
         static_cast<std::int64_t>(s.delay_ticks) * 100000;
}

struct ProductId {
  std::uint8_t reset_cause = 0;  // 1 power on, 2 internal reset, 3 watchdog, 4 external, 5 other [doc]
  std::uint8_t sw_major = 0;
  std::uint8_t sw_minor = 0;
  std::uint32_t part_number = 0;
  std::uint32_t build_number = 0;
  std::uint16_t sw_patch = 0;
};

struct FeatureResponse {
  std::uint8_t report_id = 0;
  std::uint8_t flags = 0;
  std::uint16_t sensitivity = 0;
  std::uint32_t interval_us = 0;  // what the hub will actually use: it may round the request [device]
  std::uint32_t batch_us = 0;
  std::uint32_t specific = 0;
};

enum class EventKind : std::uint8_t {
  kSample,           // a decoded sensor report
  kProductId,        // a Product ID response (0xF8)
  kFeatureResponse,  // a Get Feature response (0xFC), the hub's answer to Set Feature
  kResetComplete,    // the executable channel's "reset complete" (0x01): the hub has (re)started
  kOther,            // a control report the reader does not decode, skipped by its length
};

struct Event {
  EventKind kind = EventKind::kOther;
  std::uint8_t channel = 0;
  std::uint8_t report_id = 0;
  Sample sample;
  ProductId product;
  FeatureResponse feature;
};

enum class ParseStatus : std::uint8_t {
  kOk,
  kBadHeader,        // fewer than four bytes, or a length under 4
  kTruncated,        // the header's length is more than the bytes given
  kTruncatedReport,  // a report runs past the end of the packet
  kUnknownReport,    // an id with no known length: the rest of the packet is not walked
};

struct ParseResult {
  ParseStatus status = ParseStatus::kOk;
  std::uint16_t events = 0;     // events handed to the callback
  std::uint16_t skipped = 0;    // reports skipped by length without an event (timebase, rebase, ...)
  std::uint8_t bad_report = 0;  // the id that ended the walk, for kUnknownReport and kTruncatedReport
};

namespace detail {

inline double scaled(std::int16_t raw, double q) { return static_cast<double>(raw) / q; }

// Decodes the sensor report at p (n bytes available, at least its length) into s.
inline void decode_sample(const std::uint8_t* p, std::uint32_t base, bool has_base, Sample* s) {
  const std::uint8_t id = p[0];
  s->report_id = id;
  s->sequence = p[1];
  s->accuracy = static_cast<std::uint8_t>(p[2] & 0x03u);
  s->delay_ticks = static_cast<std::uint16_t>((static_cast<unsigned>(p[2] >> 2) << 8) | p[3]);
  s->base_ticks = base;
  s->has_base = has_base;
  s->accuracy_estimate = 0;
  double q = 256.0;
  unsigned n = 3;
  switch (id) {
    case kReportGyroscope:
      q = 512.0;
      break;
    case kReportGameRotationVector:  // Q14 quaternion; so is the rotation vector
    case kReportRotationVector:
      q = 16384.0;
      n = 4;
      break;
    case kReportMagnetometer:
      q = 16.0;
      break;
    default:  // accelerometer, linear acceleration, gravity: Q8
      break;
  }
  s->count = static_cast<std::uint8_t>(n);
  for (unsigned k = 0; k < 4; ++k) {
    if (k < n) {
      s->raw[k] = static_cast<std::int16_t>(get_u16(p + 4 + static_cast<std::size_t>(2) * k));
      s->v[k] = scaled(s->raw[k], q);
    } else {
      s->raw[k] = 0;
      s->v[k] = 0;
    }
  }
  if (id == kReportRotationVector) s->accuracy_estimate = scaled(static_cast<std::int16_t>(get_u16(p + 12)), 4096.0);
}

inline bool is_decoded_sensor(std::uint8_t id) {
  return id == kReportAccelerometer || id == kReportGyroscope || id == kReportLinearAcceleration ||
         id == kReportGravity || id == kReportGameRotationVector || id == kReportRotationVector;
}

}  // namespace detail

// False for a sample no sensor could have produced, which on this rover's bus means a flipped bit
// (see the BUS CORRUPTION note at the top): a timebase over half a second, an accelerometer or
// gravity component beyond +-8 g (the hub's range at its default [doc]), a gyro beyond +-2000 deg/s,
// or a rotation quaternion whose length is not 1 to within 0.004. A flip in a low byte of a value
// that stays inside these bounds is not caught: stationary captures bound how often it happens
// (see the PR).
inline bool plausible(const Sample& s) {
  // Real bases were 5 to 226 ticks (0.5 to 22.6 ms) and real delays 0 to 82 at 100 Hz [device]; a
  // flipped bit 15 of the base gives 3.3 s, a flipped bit 7 of the status byte 8192 ticks (0.82 s)
  // of delay: both were seen, the second in every capture.
  if (s.has_base && s.base_ticks > 5000) return false;
  if (s.delay_ticks > 1000) return false;
  switch (s.report_id) {
    case kReportAccelerometer:
    case kReportLinearAcceleration:
    case kReportGravity:
      for (unsigned k = 0; k < 3; ++k) {
        if (std::fabs(s.v[k]) > 8.0 * 9.80665) return false;
      }
      return true;
    case kReportGyroscope:
      for (unsigned k = 0; k < 3; ++k) {
        if (std::fabs(s.v[k]) > 2000.0 * 3.14159265358979323846 / 180.0) return false;
      }
      return true;
    case kReportGameRotationVector:
    case kReportRotationVector: {
      const double n = std::sqrt(s.v[0] * s.v[0] + s.v[1] * s.v[1] + s.v[2] * s.v[2] + s.v[3] * s.v[3]);
      return std::fabs(n - 1.0) <= 0.004;
    }
    default:
      return true;
  }
}

// Walks one packet (header and payload, len bytes: the header's length may be less than len, as a
// read longer than the packet pads it with zeros [device]; it may not be more) and calls
// on_event(const Event&) for each event in it. The Event passed is reused between calls: copy what
// is needed. Unknown reports end the walk (their length is not known) and say so; known ones the
// reader does not decode are skipped by length. Allocates nothing.
template <class F>
ParseResult parse_packet(const std::uint8_t* pkt, std::size_t len, F&& on_event) {
  ParseResult r;
  Header h;
  if (!parse_header(pkt, len, &h) || h.length < kHeaderSize) {
    r.status = ParseStatus::kBadHeader;
    return r;
  }
  if (h.length > len) {
    r.status = ParseStatus::kTruncated;
    return r;
  }
  const std::uint8_t* p = pkt + kHeaderSize;
  const std::uint8_t* const end = pkt + h.length;
  Event ev;
  ev.channel = h.channel;
  std::uint32_t base = 0;
  bool has_base = false;
  const auto emit = [&](EventKind k, std::uint8_t id) {
    ev.kind = k;
    ev.report_id = id;
    on_event(static_cast<const Event&>(ev));
    ++r.events;
  };
  if (h.channel == kChannelCommand) return r;  // the advertisement: not decoded
  if (h.channel == kChannelExecutable) {
    if (p < end && p[0] == 0x01) emit(EventKind::kResetComplete, 0x01);
    return r;
  }
  while (p < end) {
    const std::uint8_t id = *p;
    const std::size_t avail = static_cast<std::size_t>(end - p);
    std::size_t need = 0;
    if (h.channel == kChannelControl) {
      if (id == kReportProductIdResponse) need = kProductIdResponseSize;
      else if (id == kReportGetFeatureResponse) need = kSetFeatureSize;
      else if (id == kReportCommandResponse) need = 16;
      else if (id == kReportTimebase || id == kReportRebase) need = 5;
    } else {
      need = report_length(id);
    }
    if (need == 0) {
      r.status = ParseStatus::kUnknownReport;
      r.bad_report = id;
      return r;
    }
    if (need > avail) {
      r.status = ParseStatus::kTruncatedReport;
      r.bad_report = id;
      return r;
    }
    if (id == kReportTimebase) {
      base = get_u32(p + 1);
      has_base = true;
      ++r.skipped;
    } else if (id == kReportRebase) {
      ++r.skipped;  // only sent with batching, which the reader never turns on: not applied
    } else if (h.channel == kChannelControl && id == kReportProductIdResponse) {
      ev.product.reset_cause = p[1];
      ev.product.sw_major = p[2];
      ev.product.sw_minor = p[3];
      ev.product.part_number = get_u32(p + 4);
      ev.product.build_number = get_u32(p + 8);
      ev.product.sw_patch = get_u16(p + 12);
      emit(EventKind::kProductId, id);
    } else if (h.channel == kChannelControl && id == kReportGetFeatureResponse) {
      ev.feature.report_id = p[1];
      ev.feature.flags = p[2];
      ev.feature.sensitivity = get_u16(p + 3);
      ev.feature.interval_us = get_u32(p + 5);
      ev.feature.batch_us = get_u32(p + 9);
      ev.feature.specific = get_u32(p + 13);
      emit(EventKind::kFeatureResponse, id);
    } else if (h.channel != kChannelControl && detail::is_decoded_sensor(id)) {
      detail::decode_sample(p, base, has_base, &ev.sample);
      emit(EventKind::kSample, id);
    } else {
      emit(EventKind::kOther, id);
    }
    p += need;
  }
  return r;
}

// ---------------------------------------------------------------------------------------------
// The bus

enum class IoStatus : std::uint8_t {
  kOk,        // a packet is in the buffer
  kNone,      // nothing pending
  kError,     // the transfer failed (NACK, timeout, short read) or the packet changed between reads
  kOversize,  // the packet is longer than the buffer; it was not read
};

struct ReadResult {
  IoStatus status = IoStatus::kNone;
  std::size_t length = 0;     // the packet's length, header included
  std::int64_t time_ns = 0;   // boot clock, taken when the header read returned
};

inline std::int64_t boot_ns() {
  timespec ts;
  clock_gettime(CLOCK_BOOTTIME, &ts);
  return static_cast<std::int64_t>(ts.tv_sec) * 1000000000 + ts.tv_nsec;
}

// A failed write this long after it began did not fail on a busy hub's NACKs (a few milliseconds each): the bus is
// held. On the software bus a transfer on a clock line held low comes back, with ENXIO, after eight clock-stretch
// timeouts of 100 ms (docs/2026-12-15-sensor-presence.md, "The clock-stretch timeout").
constexpr std::int64_t kBusHeldNs = 100000000;

// A write to a hub that may be busy: `transfer` (true: written) up to 20 times, `pause` (1 ms) after each failure;
// but no other try once kBusHeldNs have passed, or one packet on a held bus would take 20 transfers of 0.8 s.
template <class Transfer, class Now, class Pause>
bool write_with_retries(Transfer&& transfer, Now&& now_ns, Pause&& pause) {
  const std::int64_t t0 = now_ns();
  for (int attempt = 0; attempt < 20; ++attempt) {
    if (transfer()) return true;
    if (now_ns() - t0 >= kBusHeldNs) return false;
    pause();
  }
  return false;
}

// The sensor on /dev/i2c-N at one address, through the kernel's i2c-dev. Every method is a few
// read() or write() calls of at most one packet each. It counts what the bus did: transactions,
// bytes, the time the syscalls took (the bus time, as the kernel's driver blocks until the
// transfer is done) and the bits on the wire (9 per byte with the address byte, plus start and stop).
class LinuxI2c {
 public:
  LinuxI2c() = default;
  LinuxI2c(const LinuxI2c&) = delete;
  LinuxI2c& operator=(const LinuxI2c&) = delete;
  ~LinuxI2c() { close(); }

  // Opens the device and selects the address (I2C_SLAVE, not I2C_SLAVE_FORCE: a kernel driver that
  // owns the address makes this fail rather than share it). False and errno on failure.
  bool open(const char* dev = "/dev/i2c-3", int address = 0x4B) {
    close();
    fd_ = ::open(dev, O_RDWR | O_CLOEXEC);
    if (fd_ < 0) return false;
    if (ioctl(fd_, I2C_SLAVE, address) < 0) {
      const int e = errno;
      close();
      errno = e;
      return false;
    }
    return true;
  }

  void close() {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
  }

  bool is_open() const { return fd_ >= 0; }
  std::int64_t now_ns() const { return boot_ns(); }
  int last_errno() const { return last_errno_; }

  // Reads one packet into buf (cap bytes). The header first; nothing pending gives kNone; a length
  // over cap gives kOversize without reading the packet; else the whole packet is read again from
  // its start and its header must agree on the length (the hub may have moved on between the two reads).
  ReadResult read_packet(std::uint8_t* buf, std::size_t cap) {
    ReadResult r;
    std::uint8_t h4[kHeaderSize];
    if (!transfer(true, h4, kHeaderSize)) {
      r.status = IoStatus::kError;
      return r;
    }
    r.time_ns = boot_ns();
    Header h;
    parse_header(h4, kHeaderSize, &h);
    if (header_says_nothing(h)) {
      r.status = IoStatus::kNone;
      return r;
    }
    if (h.length < kHeaderSize) {
      r.status = IoStatus::kError;
      last_errno_ = EPROTO;
      return r;
    }
    if (h.length > cap) {
      r.status = IoStatus::kOversize;
      r.length = h.length;
      return r;
    }
    if (!transfer(true, buf, h.length)) {
      r.status = IoStatus::kError;
      return r;
    }
    Header h2;
    parse_header(buf, h.length, &h2);
    if (h2.length != h.length || h2.channel != h.channel) {
      r.status = IoStatus::kError;
      last_errno_ = EPROTO;
      return r;
    }
    r.status = IoStatus::kOk;
    r.length = h.length;
    return r;
  }

  // Writes one packet. The hub NACKs while it is busy: retried every millisecond, up to 20 times (write_with_retries).
  bool write_packet(const std::uint8_t* pkt, std::size_t len) {
    return write_with_retries([&] { return transfer(false, const_cast<std::uint8_t*>(pkt), len); }, [] { return boot_ns(); },
                              [] {
                                timespec ts{0, 1000000};
                                nanosleep(&ts, nullptr);
                              });
  }

  // Counters since open (or reset_counters()).
  std::uint64_t transactions() const { return transactions_; }
  std::uint64_t bytes() const { return bytes_; }
  std::uint64_t wire_bits() const { return wire_bits_; }
  std::int64_t bus_ns() const { return bus_ns_; }
  void reset_counters() { transactions_ = bytes_ = wire_bits_ = 0; bus_ns_ = 0; }

 private:
  // One read() or write() of exactly n bytes; false (and last_errno_) when it fails or is short.
  bool transfer(bool reading, std::uint8_t* buf, std::size_t n) {
    const std::int64_t t0 = boot_ns();
    ssize_t got;
    do {
      got = reading ? ::read(fd_, buf, n) : ::write(fd_, buf, n);
    } while (got < 0 && errno == EINTR);
    const int e = errno;
    bus_ns_ += boot_ns() - t0;
    ++transactions_;
    bytes_ += n;
    wire_bits_ += 9 * (n + 1) + 2;
    if (got < 0) {
      last_errno_ = e;
      return false;
    }
    if (static_cast<std::size_t>(got) != n) {
      last_errno_ = EIO;
      return false;
    }
    return true;
  }

  int fd_ = -1;
  int last_errno_ = 0;
  std::uint64_t transactions_ = 0;
  std::uint64_t bytes_ = 0;
  std::uint64_t wire_bits_ = 0;
  std::int64_t bus_ns_ = 0;
};

// ---------------------------------------------------------------------------------------------
// The driver

struct Config {
  // Report intervals in microseconds, 0 = off. The hub may round them (Get Feature response).
  std::uint32_t game_rotation_us = 10000;
  std::uint32_t gyro_us = 10000;
  std::uint32_t accel_us = 10000;
  std::uint32_t gravity_us = 0;
  // Poll period. Without the INT pin the reader reads on a timer; see POLL PERIOD at the top.
  std::int64_t poll_ns = 4000000;
  std::int64_t response_timeout_ns = 500000000;   // for Product ID and the Set Feature responses
  // From the soft reset to "reset complete". [device, 2026-12-07 capture] the hub took 147 ms from our
  // reset command to its advertisement and about 17 ms more to "reset complete"; 600 ms is four times that.
  std::int64_t reset_timeout_ns = 600000000;
  std::int64_t reset_settle_ns = 100000000;       // no read this soon after the reset command
  std::int64_t stall_ns = 500000000;              // nothing from a running hub for this long: start over
  std::int64_t backoff_min_ns = 100000000;
  std::int64_t backoff_max_ns = 5000000000;
  // A hub that answers reads (it ACKs, it just says nothing or ignores us) is not an absent one: its
  // backoff stops growing here, so a hub that comes back is found again within about a second.
  std::int64_t backoff_present_max_ns = 500000000;
  std::int64_t error_timeout_ns = 300000000;      // failed reads for this long without one good: start over
  // Set Feature -> its Get Feature response. [device] the response came 37 and 42 ms after the command
  // (two clean restarts of 2026-12-07), the first sample about 10 ms after that: 150 ms is 3.5 times the
  // slower. An unconfirmed report is sent again, up to max_enable_tries sends, then the hub is started over.
  std::int64_t enable_deadline_ns = 150000000;
  int max_enable_tries = 3;
  // A running report is re-enabled when no sample of it came for this long plus five of its intervals.
  std::int64_t sample_margin_ns = 150000000;
  // A soft reset is sent only into a quiet hub: no failed read and no packet for quiesce_ns, and a restart
  // that is under way is not reset again. quiesce_max_ns ends the wait (the hub is absent, or never quiet).
  // [device] a restart is 90 to 160 ms of NACKs, then 60 ms of start-up packets.
  std::int64_t quiesce_ns = 100000000;
  std::int64_t quiesce_max_ns = 300000000;
  std::int64_t quiesce_poll_ns = 20000000;
  int max_write_tries = 8;                        // failed writes in a row (to a hub that answers reads) before starting over
  int max_packets_per_step = 64;
  bool reset_first = false;                       // soft-reset at the first start too
};

struct ReportStats {
  std::uint64_t count = 0;
  std::uint64_t lost = 0;           // by the report's sequence number
  std::int64_t max_arrival_gap_ns = 0;  // between the packets that carried two consecutive samples
  std::int64_t max_sample_gap_ns = 0;   // between their sample_time_ns
  std::int64_t first_ns = 0;
  std::int64_t last_ns = 0;         // packet time of the latest
  std::int64_t last_sample_ns = 0;
  std::uint32_t interval_us = 0;    // what the hub says it uses
  std::uint8_t last_seq = 0;
  bool seq_valid = false;  // last_seq is of this attempt; a new attempt restarts the sequence
  bool seen = false;
};

struct Stats {
  std::uint64_t packets = 0;
  std::uint64_t empty_polls = 0;
  std::uint64_t read_errors = 0;
  std::uint64_t oversize = 0;
  std::uint64_t bad_packets = 0;      // dropped whole: framing or a report id that cannot be right
  std::uint64_t implausible = 0;      // samples dropped: a value no sensor at rest or in motion gives
  std::uint64_t seq_flips = 0;        // report sequence jumps of exactly 128 (a flipped bit 7), not counted as lost
  std::uint64_t unknown_reports = 0;
  std::uint64_t write_failures = 0;
  std::uint64_t attempts = 0;         // starts, the first included
  std::uint64_t soft_resets = 0;
  std::uint64_t restarts = 0;         // failures that sent the driver back to the start
  std::uint64_t unsolicited_resets = 0;
  std::uint64_t re_enables = 0;       // Set Features sent again: a report that did not answer or did not deliver
  std::uint64_t bad_feature_responses = 0;  // Get Feature responses with an interval no request could give: not taken as enabled
  std::uint64_t write_retries = 0;    // failed writes tried again on the next poll
  std::uint64_t deferred_resets = 0;  // soft resets held back because the hub was busy restarting
  ReportStats report[kMaxReportId];
};

enum class State : std::uint8_t {
  kStart,          // about to begin an attempt
  kQuiesce,        // a soft reset is due: waiting for a quiet hub
  kResetting,      // soft reset sent, waiting for "reset complete"
  kWaitProductId,
  kWaitFeatures,
  kRunning,
  kBackoff,        // a failed attempt: no bus traffic until backoff_until
  kStopped,
};

inline const char* state_name(State s) {
  switch (s) {
    case State::kStart: return "start";
    case State::kQuiesce: return "quiesce";
    case State::kResetting: return "resetting";
    case State::kWaitProductId: return "wait-product-id";
    case State::kWaitFeatures: return "wait-features";
    case State::kRunning: return "running";
    case State::kBackoff: return "backoff";
    case State::kStopped: return "stopped";
  }
  return "?";
}

// The state machine over a Bus with
//     ReadResult read_packet(std::uint8_t* buf, std::size_t cap);
//     bool write_packet(const std::uint8_t* pkt, std::size_t len);
//     std::int64_t now_ns();
// (LinuxI2c, or the tests' fake). step() does one unit of work and returns the boot-clock time at which
// it wants to be called again; the caller sleeps until then (the driver never sleeps and never loops
// on the bus without a bound, so a dead sensor costs one failed read per poll, then backoff).
//
// An attempt: the first one drains what the hub has queued (a previous run may have left reports on),
// asks for the Product ID (proof that the SHTP stack answers), sets the features and waits for the
// hub's Get Feature responses; a later attempt, or any when reset_first is set, begins with a soft
// reset (executable channel, command 1 [doc]) and waits for "reset complete", which also turns off
// whatever the last run left on [doc]. A failed attempt (a timeout in any wait, max_consecutive_errors
// failed reads in a row, an oversized packet, silence from a running hub for stall_ns, or the hub
// restarting by itself) goes to backoff: backoff_min doubling to backoff_max, no I/O meanwhile.
template <class Bus>
class Bno08x {
 public:
  Bno08x(Bus& bus, const Config& cfg) : bus_(bus), cfg_(cfg) {}

  State state() const { return state_; }
  const Stats& stats() const { return stats_; }
  const ProductId& product_id() const { return product_; }
  bool has_product_id() const { return have_product_; }
  int consecutive_failures() const { return failures_; }

  // One unit of work; on_event(const Event&, std::int64_t packet_ns) gets every decoded event.
  template <class F>
  std::int64_t step(F&& on_event) {
    const std::int64_t now = bus_.now_ns();
    switch (state_) {
      case State::kStart:
        return begin_attempt(now, on_event);
      case State::kQuiesce:
        return quiesce(now, on_event);
      case State::kResetting:
        return wait_for(now, on_event, cfg_.reset_timeout_ns);
      case State::kWaitProductId:
      case State::kWaitFeatures:
        return wait_for(now, on_event, cfg_.response_timeout_ns);
      case State::kRunning:
        return run(now, on_event);
      case State::kBackoff:
        if (now < backoff_until_) return backoff_until_;
        state_ = State::kStart;
        return now;
      case State::kStopped:
        break;
    }
    return now + 1000000000;
  }

  // Turns every report the hub can send here off (best effort: three tries each) and stops the
  // driver. True if the hub accepted every command. A write that fails after kBusHeldNs is a bus that is
  // held, not a busy hub: nothing more is tried (the twelve tries on such a bus took over three minutes).
  bool shutdown() {
    bool ok = true;
    // All four, whatever this run enabled: a previous run may have left another one on.
    const std::uint8_t ids[4] = {kReportGameRotationVector, kReportGyroscope, kReportAccelerometer,
                                 kReportGravity};
    for (const std::uint8_t id : ids) {
      bool sent = false;
      for (int t = 0; t < 3 && !sent; ++t) {
        const std::int64_t t0 = bus_.now_ns();
        sent = send_set_feature(id, 0);
        if (!sent && bus_.now_ns() - t0 >= kBusHeldNs) {
          state_ = State::kStopped;
          return false;
        }
      }
      ok = ok && sent;
    }
    state_ = State::kStopped;
    return ok;
  }

 private:
  std::uint32_t interval_for(std::uint8_t id) const {
    switch (id) {
      case kReportGameRotationVector: return cfg_.game_rotation_us;
      case kReportGyroscope: return cfg_.gyro_us;
      case kReportAccelerometer: return cfg_.accel_us;
      case kReportGravity: return cfg_.gravity_us;
      default: return 0;
    }
  }
  bool enabled(std::uint8_t id) const { return interval_for(id) != 0; }

  bool send(std::uint8_t channel, const std::uint8_t* payload, std::size_t n) {
    std::uint8_t pkt[kHeaderSize + kSetFeatureSize];
    const std::size_t total = encode_packet(pkt, sizeof pkt, channel, tx_seq_[channel & 7], payload, n);
    if (total == 0 || !bus_.write_packet(pkt, total)) {
      ++stats_.write_failures;
      return false;
    }
    tx_seq_[channel & 7] = static_cast<std::uint8_t>(tx_seq_[channel & 7] + 1);
    return true;
  }

  bool send_set_feature(std::uint8_t id, std::uint32_t interval_us) {
    std::uint8_t p[kSetFeatureSize];
    encode_set_feature(p, id, interval_us);
    return send(kChannelControl, p, sizeof p);
  }

  bool send_product_id_request() {
    std::uint8_t p[kProductIdRequestSize];
    encode_product_id_request(p);
    return send(kChannelControl, p, sizeof p);
  }

  bool send_soft_reset() {
    const std::uint8_t p[1] = {0x01};
    return send(kChannelExecutable, p, 1);
  }

  std::int64_t fail(std::int64_t now) {
    ++stats_.restarts;
    ++failures_;
    std::int64_t b = cfg_.backoff_min_ns;
    for (int k = 1; k < failures_ && b < cfg_.backoff_max_ns; ++k) b *= 2;
    if (b > cfg_.backoff_max_ns) b = cfg_.backoff_max_ns;
    // A hub that answered reads a moment ago is present, only silent or deaf: do not back off long.
    if (answered_ && now - last_ok_read_ns_ < 2 * cfg_.error_timeout_ns && b > cfg_.backoff_present_max_ns) {
      b = cfg_.backoff_present_max_ns;
    }
    state_ = State::kBackoff;
    backoff_until_ = now + b;
    return backoff_until_;
  }

  template <class F>
  std::int64_t begin_attempt(std::int64_t now, F& on_event) {
    ++stats_.attempts;
    for (ReportStats& r : stats_.report) r.seq_valid = false;
    confirmed_ = 0;
    deadline_ = 0;
    pending_sets_ = 0;
    pid_pending_ = false;
    write_fail_streak_ = 0;
    reset_tries_ = 0;
    deferred_this_attempt_ = false;
    answered_ = false;
    for (std::size_t k = 0; k < kMaxReportId; ++k) {
      tries_[k] = 0;
      sample_tries_[k] = 0;
      due_[k] = 0;
      sample_due_[k] = 0;
    }
    const bool reset = cfg_.reset_first || (failures_ > 0 && !hub_restarted_);
    hub_restarted_ = false;
    if (reset) {
      // Not at once: a hub that is restarting by itself must not get a reset on top of its own.
      state_ = State::kQuiesce;
      deadline_ = now + cfg_.quiesce_max_ns;
      return now;
    }
    // Drain what a previous run left queued, so the wait for the Product ID sees only its answer.
    for (int k = 0; k < cfg_.max_packets_per_step; ++k) {
      const ReadResult r = read_one(now, on_event, false);
      if (r.status != IoStatus::kOk) break;
    }
    pid_pending_ = true;
    state_ = State::kWaitProductId;
    deadline_ = now + cfg_.response_timeout_ns;
    if (!try_product_id()) return fail(now);
    next_poll_ = now + cfg_.poll_ns;
    return next_poll_;
  }

  // The Product ID request, sent again on the next poll when a write fails (to a hub that answers reads).
  bool try_product_id() {
    if (!pid_pending_) return true;
    if (send_product_id_request()) {
      pid_pending_ = false;
      write_fail_streak_ = 0;
      return true;
    }
    ++stats_.write_retries;
    return answered_ && ++write_fail_streak_ < cfg_.max_write_tries;
  }

  // Waits for a quiet hub, then sends the soft reset. A hub that restarts by itself meanwhile is
  // taken as restarted: no reset of ours.
  template <class F>
  std::int64_t quiesce(std::int64_t now, F& on_event) {
    got_reset_ = false;
    poll(now, on_event);
    if (got_reset_) return hub_restarted(now);
    const bool quiet = answered_ && now - last_activity_ns_ >= cfg_.quiesce_ns;
    if (!quiet && now < deadline_) {
      if (!deferred_this_attempt_ && now - last_activity_ns_ < cfg_.quiesce_ns) {
        deferred_this_attempt_ = true;
        ++stats_.deferred_resets;
      }
      next_poll_ = now + cfg_.quiesce_poll_ns;
      return next_poll_;
    }
    ++stats_.soft_resets;
    if (send_soft_reset()) {
      state_ = State::kResetting;
      deadline_ = now + cfg_.reset_timeout_ns;
      next_poll_ = now + cfg_.reset_settle_ns;
      return next_poll_;
    }
    // The hub NACKed the write: it is busy. Wait for quiet again, a few times, unless it never answered.
    ++stats_.write_retries;
    if (!answered_ || ++reset_tries_ >= 3) return fail(now);
    last_activity_ns_ = now;
    deadline_ = now + cfg_.quiesce_max_ns;
    next_poll_ = now + cfg_.quiesce_poll_ns;
    return next_poll_;
  }

  std::int64_t budget_ns(std::uint8_t id) const {
    return cfg_.sample_margin_ns + 5 * static_cast<std::int64_t>(interval_for(id)) * 1000;
  }

  // Sends the Set Features that are pending (first sends, retries of failed writes) or overdue
  // (no response by enable_deadline_ns). False: start over.
  bool service_enables(std::int64_t now) {
    for (const std::uint8_t id : {kReportGameRotationVector, kReportGyroscope, kReportAccelerometer,
                                  kReportGravity}) {
      if (!enabled(id)) continue;
      const std::uint32_t bit = 1u << id;
      bool send_now = (pending_sets_ & bit) != 0;
      if (!send_now && (confirmed_ & bit) == 0 && now >= due_[id]) {
        if (tries_[id] >= cfg_.max_enable_tries) return false;
        send_now = true;
      }
      if (!send_now) continue;
      if (send_set_feature(id, interval_for(id))) {
        if (tries_[id] > 0) ++stats_.re_enables;
        ++tries_[id];
        pending_sets_ &= ~bit;
        due_[id] = now + cfg_.enable_deadline_ns;
        write_fail_streak_ = 0;
      } else {
        ++stats_.write_retries;
        pending_sets_ |= bit;
        if (!answered_ || ++write_fail_streak_ >= cfg_.max_write_tries) return false;
      }
    }
    return true;
  }

  // Running: a wanted report that has delivered no sample for its budget is enabled again.
  bool service_samples(std::int64_t now) {
    for (const std::uint8_t id : {kReportGameRotationVector, kReportGyroscope, kReportAccelerometer,
                                  kReportGravity}) {
      if (!enabled(id) || now < sample_due_[id]) continue;
      if (sample_tries_[id] >= cfg_.max_enable_tries) return false;
      if (send_set_feature(id, interval_for(id))) {
        ++stats_.re_enables;
        ++sample_tries_[id];
        sample_due_[id] = now + budget_ns(id);
        write_fail_streak_ = 0;
      } else {
        ++stats_.write_retries;
        if (++write_fail_streak_ >= cfg_.max_write_tries) return false;
      }
    }
    return true;
  }

  // Reads one packet and parses it. forward = false: the events are dropped (the drain).
  template <class F>
  ReadResult read_one(std::int64_t, F& on_event, bool forward) {
    std::uint8_t buf[kMaxPacket];
    const ReadResult r = bus_.read_packet(buf, sizeof buf);
    if (r.status == IoStatus::kNone || r.status == IoStatus::kOk) {
      answered_ = true;
      last_ok_read_ns_ = bus_.now_ns();
    }
    if (r.status != IoStatus::kNone) last_activity_ns_ = bus_.now_ns();
    switch (r.status) {
      case IoStatus::kNone:
        ++stats_.empty_polls;
        consecutive_errors_ = 0;
        break;
      case IoStatus::kError:
        ++stats_.read_errors;
        if (consecutive_errors_++ == 0) first_error_ns_ = bus_.now_ns();
        break;
      case IoStatus::kOversize:  // a header read with a flipped length bit; the real packet is still there
        ++stats_.oversize;
        if (consecutive_errors_++ == 0) first_error_ns_ = bus_.now_ns();
        break;
      case IoStatus::kOk: {
        consecutive_errors_ = 0;
        ++stats_.packets;
        // Walk the packet once with no effect: only a packet that is whole and made of reports the
        // table knows is delivered. A packet with a flipped bit or a shifted bit stream (see the
        // header: the bus corrupts about one packet in fifty) is dropped as a whole.
        const ParseResult chk = parse_packet(buf, r.length, [](const Event&) {});
        if (chk.status != ParseStatus::kOk || !framing_ok(buf, r.length)) {
          ++stats_.bad_packets;
          if (chk.status == ParseStatus::kUnknownReport) ++stats_.unknown_reports;
          break;
        }
        parse_packet(buf, r.length, [&](const Event& e) { handle(e, r.time_ns, on_event, forward); });
        break;
      }
    }
    return r;
  }

  // A sensor channel packet starts with the timebase reference [device: every one did]; the others
  // may not, but a control or executable packet is short.
  static bool framing_ok(const std::uint8_t* pkt, std::size_t len) {
    Header h;
    if (!parse_header(pkt, len, &h)) return false;
    if (h.channel == kChannelSensor) return h.length > kHeaderSize && pkt[kHeaderSize] == kReportTimebase;
    return h.channel <= kChannelSensor + 2;
  }

  template <class F>
  void handle(const Event& e, std::int64_t packet_ns, F& on_event, bool forward) {
    switch (e.kind) {
      case EventKind::kProductId:
        // The hub answers with several (one per component); the first is the sensor hub application.
        if (!got_product_) {
          product_ = e.product;
          have_product_ = true;
        }
        got_product_ = true;
        break;
      case EventKind::kFeatureResponse:
        if (e.feature.report_id < kMaxReportId) {
          const std::uint32_t want = interval_for(e.feature.report_id);
          // A response is believed only when its interval could be an answer to our request: the hub
          // may round it, a bit flip on the wire gives something like 4294922000 us (seen 2026-12-07).
          const std::uint32_t got = e.feature.interval_us;
          const bool plausible_interval = want != 0 && got >= want / 8 && got <= static_cast<std::uint64_t>(want) * 8;
          if (want != 0 && got != 0 && !plausible_interval) {
            ++stats_.bad_feature_responses;
          } else {
            stats_.report[e.feature.report_id].interval_us = got;
            if (got != 0 && want != 0) confirmed_ |= 1u << (e.feature.report_id & 31);
          }
        }
        break;
      case EventKind::kResetComplete:
        got_reset_ = true;
        break;
      case EventKind::kSample:
        if (!plausible(e.sample)) {
          ++stats_.implausible;
          return;
        }
        if (forward && !note_sample(e.sample, packet_ns)) return;
        break;
      case EventKind::kOther:
        break;
    }
    if (forward) on_event(e, packet_ns);
  }

  // False when the sample is to be dropped.
  bool note_sample(const Sample& s, std::int64_t packet_ns) {
    if (s.report_id >= kMaxReportId) return true;
    ReportStats& r = stats_.report[s.report_id];
    const std::int64_t t = sample_time_ns(packet_ns, s);
    if (r.seen) {
      if (r.seq_valid) {
        const std::uint8_t jump = static_cast<std::uint8_t>(s.sequence - static_cast<std::uint8_t>(r.last_seq + 1));
        if (jump == 128) {
          ++stats_.seq_flips;  // a flipped bit 7 in the counter: the sample is dropped, no loss counted
          return false;
        } else {
          r.lost += jump;
        }
      }
      if (packet_ns - r.last_ns > r.max_arrival_gap_ns) r.max_arrival_gap_ns = packet_ns - r.last_ns;
      if (t - r.last_sample_ns > r.max_sample_gap_ns) r.max_sample_gap_ns = t - r.last_sample_ns;
    } else if (r.count == 0) {
      r.first_ns = packet_ns;
    }
    r.seen = true;
    r.seq_valid = true;
    ++r.count;
    r.last_seq = s.sequence;
    r.last_ns = packet_ns;
    r.last_sample_ns = t;
    confirmed_ |= 1u << (s.report_id & 31);
    sample_due_[s.report_id] = packet_ns + budget_ns(s.report_id);
    sample_tries_[s.report_id] = 0;
    last_data_ns_ = packet_ns;
    return true;
  }

  // Drains the hub (up to max_packets_per_step). Returns false when the attempt must be abandoned.
  template <class F>
  bool poll(std::int64_t now, F& on_event) {
    for (int k = 0; k < cfg_.max_packets_per_step; ++k) {
      const ReadResult r = read_one(now, on_event, true);
      if (r.status == IoStatus::kNone) return true;
      if (r.status == IoStatus::kError || r.status == IoStatus::kOversize) {
        // A hub that is busy, or rebooting after the soft reset, NACKs for a while: that is waited
        // out, up to error_timeout_ns in a row (the reset wait has its own, longer, deadline).
        return state_ == State::kResetting || state_ == State::kQuiesce || now - first_error_ns_ < cfg_.error_timeout_ns;
      }
    }
    return true;
  }

  std::uint32_t wanted_mask() const {
    std::uint32_t m = 0;
    const std::uint8_t ids[4] = {kReportGameRotationVector, kReportGyroscope, kReportAccelerometer,
                                 kReportGravity};
    for (std::uint8_t id : ids) {
      if (enabled(id)) m |= 1u << id;
    }
    return m;
  }

  template <class F>
  std::int64_t wait_for(std::int64_t now, F& on_event, std::int64_t) {
    if (now < next_poll_ && state_ == State::kResetting) return next_poll_;
    got_product_ = false;
    got_reset_ = false;
    if (!poll(now, on_event)) return fail(now);
    if (got_reset_ && (state_ == State::kWaitProductId || state_ == State::kWaitFeatures)) {
      return hub_restarted(now);
    }
    if (state_ == State::kResetting && got_reset_) {
      pid_pending_ = true;
      state_ = State::kWaitProductId;
      deadline_ = now + cfg_.response_timeout_ns;
      if (!try_product_id()) return fail(now);
    } else if (state_ == State::kWaitProductId && !pid_pending_ && got_product_) {
      confirmed_ = 0;
      pending_sets_ = wanted_mask();
      state_ = State::kWaitFeatures;
      deadline_ = now + cfg_.response_timeout_ns;
      if (!service_enables(now)) return fail(now);
    } else if (state_ == State::kWaitProductId) {
      if (!try_product_id()) return fail(now);
    } else if (state_ == State::kWaitFeatures) {
      if (!service_enables(now)) return fail(now);
      if ((confirmed_ & wanted_mask()) == wanted_mask()) {
        state_ = State::kRunning;
        failures_ = 0;
        consecutive_errors_ = 0;
        last_data_ns_ = now;
        next_poll_ = now;
        write_fail_streak_ = 0;
        for (std::uint8_t id : {kReportGameRotationVector, kReportGyroscope, kReportAccelerometer,
                                kReportGravity}) {
          if (enabled(id) && sample_due_[id] < now) sample_due_[id] = now + budget_ns(id);
          sample_tries_[id] = 0;
        }
      }
    }
    if (state_ != State::kRunning && now >= deadline_) return fail(now);
    next_poll_ = now + cfg_.poll_ns;
    return state_ == State::kRunning ? now : next_poll_;
  }

  // The hub restarted by itself (it does, every few seconds, on this bus: see the top): it is
  // alive and its features are gone, so start over at once, without a reset and without backoff.
  std::int64_t hub_restarted(std::int64_t now) {
    ++stats_.unsolicited_resets;
    hub_restarted_ = true;
    state_ = State::kStart;
    return now;
  }

  template <class F>
  std::int64_t run(std::int64_t now, F& on_event) {
    got_reset_ = false;
    if (!poll(now, on_event)) return fail(now);
    if (got_reset_) return hub_restarted(now);
    if (now - last_data_ns_ > cfg_.stall_ns) return fail(now);
    if (!service_samples(now)) return fail(now);
    // A fixed-rate schedule from the last deadline, so the period does not drift with the work.
    next_poll_ += cfg_.poll_ns;
    if (next_poll_ <= now) next_poll_ = now + cfg_.poll_ns;
    return next_poll_;
  }

  Bus& bus_;
  Config cfg_;
  Stats stats_;
  ProductId product_;
  State state_ = State::kStart;
  std::int64_t backoff_until_ = 0;
  std::int64_t deadline_ = 0;
  std::int64_t next_poll_ = 0;
  std::int64_t last_data_ns_ = 0;
  std::uint32_t confirmed_ = 0;
  std::uint8_t tx_seq_[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  int failures_ = 0;
  int consecutive_errors_ = 0;
  std::int64_t first_error_ns_ = 0;
  bool have_product_ = false;
  bool got_product_ = false;
  bool got_reset_ = false;
  bool hub_restarted_ = false;
  // Recovery bookkeeping.
  bool answered_ = false;                 // a read of this attempt got an answer (a packet or "nothing"): the hub is present
  bool pid_pending_ = false;
  bool deferred_this_attempt_ = false;
  int write_fail_streak_ = 0;
  int reset_tries_ = 0;
  std::int64_t last_activity_ns_ = 0;     // the last failed read or packet
  std::int64_t last_ok_read_ns_ = 0;
  std::uint32_t pending_sets_ = 0;        // Set Features to send (bit per report id)
  std::int64_t due_[kMaxReportId] = {};   // a Set Feature unconfirmed by then is sent again
  int tries_[kMaxReportId] = {};
  std::int64_t sample_due_[kMaxReportId] = {};  // running: no sample by then, send the Set Feature again
  int sample_tries_[kMaxReportId] = {};
};

// ---------------------------------------------------------------------------------------------
// The raw capture format (imu_dump --raw): the tests' fixture and any later replay read it.
//   8 bytes   "BNO8RAW1"
//   records   int64 t_ns (boot clock, little endian), uint16 length, uint8 direction (0 a packet read
//             from the sensor, 1 a packet written to it, 2 a failed read: one byte, the errno, 3 a
//             packet too long for the buffer: one byte, the errno), uint8 reserved (0), then the bytes.
constexpr char kRawMagic[8] = {'B', 'N', 'O', '8', 'R', 'A', 'W', '1'};
constexpr std::size_t kRawRecordHeader = 12;

inline std::size_t encode_raw_record(std::uint8_t* out, std::size_t cap, std::int64_t t_ns,
                                     std::uint8_t direction, const std::uint8_t* pkt, std::size_t len) {
  if (len > 0xFFFF || kRawRecordHeader + len > cap) return 0;
  for (unsigned k = 0; k < 8; ++k) {
    out[k] = static_cast<std::uint8_t>((static_cast<std::uint64_t>(t_ns) >> (8 * k)) & 0xFFu);
  }
  put_u16(out + 8, static_cast<std::uint16_t>(len));
  out[10] = direction;
  out[11] = 0;
  std::memcpy(out + kRawRecordHeader, pkt, len);
  return kRawRecordHeader + len;
}

struct RawRecord {
  std::int64_t t_ns = 0;
  std::uint8_t direction = 0;
  const std::uint8_t* packet = nullptr;
  std::size_t length = 0;
};

// Walks a capture held in memory (the file's bytes, magic included). next() returns false at the end
// or at a record that is cut short (ok() then says false).
class RawReader {
 public:
  RawReader(const std::uint8_t* data, std::size_t n) : p_(data), n_(n) {
    ok_ = n >= sizeof kRawMagic && std::memcmp(data, kRawMagic, sizeof kRawMagic) == 0;
    at_ = ok_ ? sizeof kRawMagic : n;
  }
  bool next(RawRecord* r) {
    if (!ok_ || at_ == n_) return false;
    if (n_ - at_ < kRawRecordHeader) { ok_ = false; return false; }
    const std::uint8_t* h = p_ + at_;
    std::uint64_t t = 0;
    for (unsigned k = 0; k < 8; ++k) t |= static_cast<std::uint64_t>(h[k]) << (8 * k);
    const std::size_t len = get_u16(h + 8);
    if (n_ - at_ - kRawRecordHeader < len) { ok_ = false; return false; }
    r->t_ns = static_cast<std::int64_t>(t);
    r->direction = h[10];
    r->packet = h + kRawRecordHeader;
    r->length = len;
    at_ += kRawRecordHeader + len;
    return true;
  }
  bool ok() const { return ok_; }

 private:
  const std::uint8_t* p_;
  std::size_t n_;
  std::size_t at_ = 0;
  bool ok_ = false;
};

}  // namespace bno08x
}  // namespace rover

#endif  // ROVER_IMU_BNO08X_HPP
